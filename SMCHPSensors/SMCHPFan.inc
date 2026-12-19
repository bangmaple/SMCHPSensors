//  SMCHPFan.inc (SMCHPSensors >= 1.1.0): fan control for the HP ProBook 4 G1i, opt-in, included by SMCHPSensors.cpp.
//  Mechanism (proven from the firmware AML, see the stage README):
//    HP BIOS WMI device \_SB.WMIV (PNP0C14, GUID 5FB7F034-2C63-45E9-BE91-3D44E2C707E4), HP command type 0x28
//    "thermal status": WMIV.STMM (set) / WMIV.GTMS (get), reached from Windows through WMPV -> HVWP.
//      STMM {0x30, 1, count} -> EC0.FTGC (EC RAM 0x2F, fan 1 target tach count) = count (1.1.2 uses this raw form;
//                              {0x23,1,pct} = \_TZ.CTCT(pct) = 0x3C000 / (pct * AMFR / 100), clamped to <= 0xF4)
//      FTGC = 0xFF           -> HP's own "reset thermal test" command 0xAA writes exactly this (hand-back value)
//      1.1.2 hardware fact: at idle the EC itself writes FTGC (its live target, 0x51 -> 0x43 -> 0x41 tracking FRDC),
//      so 0xFF is not an idle state; whether the EC honours a host value is exactly what mode 3 tests.
//      GTMS {0x08} -> byte 2 = FTGC, GTMS {0x07} -> byte 2 = FRDC (EC 0x2E, measured tach count; rpm = 0x3C000/count)
//    So the EC takes a variable target speed (percent of the BIOS max-RPM AMFR), not only on/off.
//    The kext calls STMM/GTMS directly (pure AML: EC0.ECMX mutex + 8-bit EC RAM accesses), not WMPV, so no SMI.
//    Only FTGC is ever written; never the zone temperature overrides (CRZN/TEMP), AFAN or any trip point.
//  Modes (debug.hpfan.mode, root):  0 off (EC auto, no EC writes)  1 monitor (read only)  2 auto (EC auto, max above
//    on-threshold)  3 test max for 60 s  4 max  5 manual (debug.hpfan.target pct, or rpm if >= 500)  6 curve
//    (debug.hpfan.curve "t:pct,...").  In 5/6 the speed is never below a temperature floor (min pct at <= floor C,
//    rising linearly to 100 % at the on-threshold) and the over-temperature override (>= on C -> 100 % until <= off C)
//    always applies.  CPU thermal protection (TCC/PROCHOT at TjMax, EC critical shutdown) is independent of the fan.
//  SMC: F0Mn F0Mx F0Tg F0Md FS! (writable; fan apps' manual mode -> mode 5) - FNum/F0Ac stay with SMCSuperIO unless
//    boot-arg smchpfanac=1.  SMC writes are only acted on in modes >= 2 (not in off/monitor).
//  1.2.0: modes 7 "table" / 8 "table-on" select the HP EC fan table instead of a target: EC0.AFAN (EC RAM 0x2D) = 1
//    while pkg >= tblOn C (default 85, boot-arg smchpfantblon) for 2 samples (mode 7) or always (mode 8), else 0.
//    AFAN is what Windows writes through Intel DTT (IETM.IMOK -> PNVN: AFAN = FANS); HP's DTT data vault uses only
//    FANS 0 (all normal policies) and 1 ("H28_UMA_AC_Performance", "H28_UMA_Safety mode").  The EC keeps its own
//    closed-loop curve and protections; only the curve choice changes.  Needs SSDT-HPFANTBL (\_SB.WMIV.XFTB: writes
//    only 0/1, Darwin-gated, EC0.ECMX).  Every write is read back; AFAN = 0 is restored on leaving 7/8, mode 0, sleep,
//    shutdown, stop and on any fault.  A boot AFAN other than 0/1 disables the table modes (unknown BIOS value).
//  Safety: nothing at all unless boot-arg smchpfan=1|2|4|5|6|7|8.  -smchpfanoff = kill switch.  Control only when: WMIV
//  found, CTCT(100) gives a sane count (0x10..0x60 = 2560..15360 rpm), FTGC read 0xFF at module start, and every
//  write is verified by read-back; the first failure disables control for the boot and restores 0xFF.  EC auto is
//  restored on mode 0/1, on sleep, shutdown/restart and in stop().  After a panic nothing can restore: the fan stays
//  at its last target until the EC resets or root writes debug.hpfan.mode=0, which always writes FTGC = 0xFF and, if
//  that leftover was the only start-gate failure, re-enables control.

#include <IOKit/acpi/IOACPIPlatformDevice.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IOMessage.h>

class SMCHPFan : public OSObject {
	OSDeclareDefaultStructors(SMCHPFan)
public:
	enum { kModeOff = 0, kModeMonitor = 1, kModeAuto = 2, kModeTest = 3, kModeMax = 4, kModeManual = 5, kModeCurve = 6, kModeTable = 7, kModeTableOn = 8, kModeCount };
	static constexpr int kCurveMax = 8;
	IOWorkLoop *wl {nullptr};
	IOTimerEventSource *timer {nullptr};
	IONotifier *sleepNotifier {nullptr}, *haltNotifier {nullptr};
	IOACPIPlatformDevice *wmiv {nullptr}, *cpuz {nullptr};
	IOService *owner {nullptr};
	IOSimpleLock *lock {nullptr};
	bool ctctAbs {true};
	IOReturn ctctRc[2] {kIOReturnNotFound, kIOReturnNotFound};
	int maxSrc {0};   // 0 none, 1 boot-arg, 2 CTCT(100), 3 GFSD estimate
	uint8_t gfsdBoot {0}; uint64_t raw1B1 {0};
	bool viaWmi {false}, probeWanted {false}, probed {false};   // 1.1.3: smchpfanwmi=1 / smchpfanprobe=1
	char probeRes[200] {"not run"};
	// configuration
	int rootMode {-1}, bootMode {0}, onC {75}, offC {70}, upN {1}, downN {3}, minOnS {10}, pollMs {2000}, floorC {60}, minPct {30};
	bool force {false}, smcAc {false};
	// requests (sysctl / SMC writers; read by the workloop)
	volatile SInt32 reqMode {0}, reqTarget {60}, smcTgRpm {0}, reqRestore {0};
	int curveN {0}; uint8_t curveT[kCurveMax] {}, curveP[kCurveMax] {};   // under lock
	// runtime (mutated on the workloop / under its gate; copied under lock for readers)
	int mode {0}, prevMode {0};
	bool suspended {false}, controlOk {false}, hot {false}, everWrote {false};
	uint32_t tjMax {110}, maxCount {0}, maxRpm {0}, bootFtgc {0x100}, ftgc {0x100}, frdc {0}, pct {0};
	int curPct {0};                // 0 = EC auto (FTGC 0xFF), else the percent we set
	uint32_t curCount {0xFF};
	int tempC {-1}, tempMax {-1}, upCnt {0}, downCnt {0}, lowerCnt {0}, mismatch {0}, restoreFail {0}, wantLast {0};
	uint32_t ticks {0}, transitions {0}, acpiErr {0}, tempErr {0}, writes {0}, reasserts {0}, smcWrites {0};
	uint64_t lastHotAt {0}, testUntil {0};
	char fault[96] {"none"};
	char lastEvent[96] {"start"};
	// 1.2.0 EC fan table (AFAN) state
	bool tblOk {false}, tblHot {false}, tblWrote {false};
	int tblOn {85}, tblOff {75}, tblMinS {30}, tblUp {0}, tblDown {0}, tblMis {0};
	uint64_t tblHotAt {0};
	uint32_t bootAfan {0x100}, afan {0x100}, curTbl {0}, tblWrites {0};
	char tblWhy[64] {"not checked"};

	static SMCHPFan *create(IOService *owner);
	void addSmcKeys(VirtualSMCAPI::KeyStorage &data);
	void tick();
	void schedule(uint32_t ms);
	bool readTemp(int *c);
	bool gtms(uint8_t sel, uint8_t *b2, uint8_t *b0 = nullptr);
	bool ctct(uint32_t p, uint32_t *count);
	bool stmmRaw(uint8_t countOrFF);
	bool xftb(uint32_t arg, uint32_t *afanOut);
	bool setTable(uint32_t v, const char *why);
	bool wmpv(uint32_t cmd, uint32_t type, const uint8_t *in, uint32_t inLen, uint8_t *out, uint32_t outLen, uint32_t *rc);
	void probeWmi();
	uint32_t countFor(int p) const;
	bool applyPct(int p, const char *why);
	bool applyAuto(const char *why);
	int floorPct(int t) const;
	int curvePct(int t);
	void setFault(const char *f);
	void publish();
	void quiesce(const char *why);   // with the workloop gate held
	void shutdown(const char *why);
	static IOReturn sleepHandler(void *target, void *ref, UInt32 msg, IOService *prov, void *arg, vm_size_t sz);
	static IOReturn haltHandler(void *target, void *ref, UInt32 msg, IOService *prov, void *arg, vm_size_t sz);
	void free() override {
		if (sleepNotifier) { sleepNotifier->remove(); sleepNotifier = nullptr; }
		if (haltNotifier) { haltNotifier->remove(); haltNotifier = nullptr; }
		if (timer) { timer->cancelTimeout(); if (wl) wl->removeEventSource(timer); OSSafeReleaseNULL(timer); }
		OSSafeReleaseNULL(wl); OSSafeReleaseNULL(wmiv); OSSafeReleaseNULL(cpuz);
		if (lock) { IOSimpleLockFree(lock); lock = nullptr; }
		OSObject::free();
	}
};
OSDefineMetaClassAndStructors(SMCHPFan, OSObject)

static SMCHPFan *gFan;

static inline uint32_t fanCountToRpm(uint32_t c) { return (c && c < 0xF5) ? (0x3C000 + c / 2) / c : 0; }

static IOACPIPlatformDevice *fanFindAcpi(const char *name) {
	IOACPIPlatformDevice *found = nullptr;
	IORegistryIterator *it = IORegistryIterator::iterateOver(gIOACPIPlane, kIORegistryIterateRecursively);
	if (!it) return nullptr;
	while (auto *e = it->getNextObject()) {
		const char *n = e->getName(gIOACPIPlane);
		if (n && !strncmp(n, name, 4) && (n[4] == 0 || n[4] == '@')) {
			if (auto *d = OSDynamicCast(IOACPIPlatformDevice, e)) { d->retain(); found = d; break; }
		}
	}
	it->release();
	return found;
}

static int fanArg(const char *name, int def, int lo, int hi) {
	int v = def;
	if (PE_parse_boot_argn(name, &v, sizeof v) && v >= lo && v <= hi) return v;
	return def;
}

// "t:p,t:p,..." (ascending t, 30..100 C, p 0..100) -> arrays; returns count or -1
static int fanParseCurve(const char *s, uint8_t *t, uint8_t *p) {
	int n = 0, a = -1, b = -1, *cur = &a;
	for (;; s++) {
		const char ch = *s;
		if (ch >= '0' && ch <= '9') { if (*cur < 0) *cur = 0; *cur = *cur * 10 + (ch - '0'); if (*cur > 1000) return -1; }
		else if (ch == ':' && cur == &a && a >= 0) cur = &b;
		else if (ch == ',' || ch == 0 || ch == '\n') {
			if (a < 0 && b < 0 && ch != ',') break;
			if (a < 30 || a > 100 || b < 0 || b > 100 || n >= SMCHPFan::kCurveMax || (n && a <= t[n - 1])) return -1;
			t[n] = (uint8_t)a; p[n] = (uint8_t)b; n++; a = b = -1; cur = &a;
			if (ch != ',') break;
		} else if (ch != ' ') return -1;
	}
	return n ? n : -1;
}

void SMCHPFan::setFault(const char *f) {
	IOSimpleLockLock(lock); strlcpy(fault, f, sizeof fault); IOSimpleLockUnlock(lock);
	IOLog("SMCHPSensors fan: FAULT %s\n", f);
}

bool SMCHPFan::readTemp(int *c) {
	uint64_t v = 0;
	if (!rdmsr64c(0x1B1, &v)) { tempErr++; return false; }    // IA32_PACKAGE_THERM_STATUS (package scope)
	raw1B1 = v;
	if (!(v & (1ULL << 31))) { tempErr++; return false; }    // reading valid
	// temp = TjMax (MSR 0x1A2 23:16) - readout (22:16), as Linux coretemp; the TCC offset (29:24) moves the throttle
	// point, not the temperature
	const int t = (int)tjMax - (int)((v >> 16) & 0x7F);
	if (t < 0 || t > 125) { tempErr++; return false; }
	*c = t;
	return true;
}

// GTMS {sel}: Package {status, Buffer(0x80)}; b2 = byte 2 (FTGC for 0x08, FRDC for 0x07); b0 = byte 0 (byte 1 for 0x03)
bool SMCHPFan::gtms(uint8_t sel, uint8_t *b2, uint8_t *b0) {
	if (!wmiv) return false;
	OSData *arg = OSData::withBytes(&sel, 1);
	if (!arg) return false;
	OSObject *p[1] = {arg}, *res = nullptr;
	IOReturn r = wmiv->evaluateObject("GTMS", &res, p, 1);
	arg->release();
	bool ok = false;
	if (r == kIOReturnSuccess) {
		auto *a = OSDynamicCast(OSArray, res);
		auto *st = a && a->getCount() >= 2 ? OSDynamicCast(OSNumber, a->getObject(0)) : nullptr;
		auto *d = a && a->getCount() >= 2 ? OSDynamicCast(OSData, a->getObject(1)) : nullptr;
		if (st && st->unsigned32BitValue() == 0 && d && d->getLength() >= 3) {
			const uint8_t *bb = static_cast<const uint8_t *>(d->getBytesNoCopy());
			if (b2) *b2 = bb[2];
			if (b0) *b0 = sel == 0x03 ? bb[1] : bb[0];
			ok = true;
		}
	}
	OSSafeReleaseNULL(res);
	if (!ok) acpiErr++;
	return ok;
}

// \_TZ.CTCT(pct): pure arithmetic on AMFR (no EC access) = the FTGC value STMM 0x23 will write
bool SMCHPFan::ctct(uint32_t p, uint32_t *count) {
	OSNumber *n = OSNumber::withNumber((unsigned long long)p, 32);
	if (!n) return false;
	OSObject *a[1] = {n}, *res = nullptr;
	IOReturn r = kIOReturnNotFound;
	if (ctctAbs && wmiv) { r = ctctRc[0] = wmiv->evaluateObject("\\_TZ.CTCT", &res, a, 1); if (r != kIOReturnSuccess) ctctAbs = false; }
	if (r != kIOReturnSuccess && cpuz) { OSSafeReleaseNULL(res); r = ctctRc[1] = cpuz->evaluateObject("^CTCT", &res, a, 1); }
	bool ok = false;
	if (r == kIOReturnSuccess) if (auto *v = OSDynamicCast(OSNumber, res)) { *count = v->unsigned32BitValue(); ok = true; }
	OSSafeReleaseNULL(res); n->release();
	if (!ok) acpiErr++;
	return ok;
}

// STMM {0x30, 1, v}: Local1 = 1 -> only EC0.FTGC = v (FT2C/FT3C need Local1 > 1). No AMFR/CTCT involved.
// 1.1.3: \_SB.WMIV.WMPV(0, mid, {'SECU', cmd, type, size, data}) = the Windows / Linux hp-wmi entry: WVPI stores the
// request, HSWS(0x80F3) raises the HP SMI first (SMM may handle it), and HVWP's ASL handler runs when SMM leaves
// PVWS = 3.  Result buffer: 'PASS'/'FAIL' signature, FRTC (low 16 bits 0 = OK), then outLen data bytes.
bool SMCHPFan::wmpv(uint32_t cmd, uint32_t type, const uint8_t *in, uint32_t inLen, uint8_t *out, uint32_t outLen, uint32_t *rc) {
	if (!wmiv || inLen > 128 || outLen > 128) return false;
	uint8_t req[16 + 128] = {};
	const uint32_t hdr[4] = {0x55434553, cmd, type, inLen};   // little-endian dwords, as struct bios_args
	memcpy(req, hdr, sizeof hdr);
	if (inLen) memcpy(req + 16, in, inLen);
	const uint32_t mid = outLen == 0 ? 1 : outLen <= 4 ? 2 : 3;   // PVSZ: 0, 4, 0x80 bytes (encode_outsize_for_pvsz)
	OSNumber *inst = OSNumber::withNumber(0ULL, 32), *m = OSNumber::withNumber((unsigned long long)mid, 32);
	OSData *buf = OSData::withBytes(req, 16 + inLen);
	OSObject *a[3] = {inst, m, buf}, *res = nullptr;
	IOReturn r = (inst && m && buf) ? wmiv->evaluateObject("WMPV", &res, a, 3) : kIOReturnNoMemory;
	OSSafeReleaseNULL(inst); OSSafeReleaseNULL(m); OSSafeReleaseNULL(buf);
	bool ok = false;
	if (r == kIOReturnSuccess) if (auto *d = OSDynamicCast(OSData, res)) if (d->getLength() >= 8) {
		const uint8_t *bb = static_cast<const uint8_t *>(d->getBytesNoCopy());
		uint32_t sig, frtc; memcpy(&sig, bb, 4); memcpy(&frtc, bb + 4, 4);
		if (rc) *rc = frtc;
		ok = sig == 0x53534150 && (frtc & 0xFFFF) == 0;
		if (ok && out && outLen) { const uint32_t n = d->getLength() - 8 < outLen ? d->getLength() - 8 : outLen; memcpy(out, bb + 8, n); }
	}
	if (r != kIOReturnSuccess && rc) *rc = 0xE0000000u | (uint32_t)(r & 0xFFFF);
	OSSafeReleaseNULL(res);
	return ok;
}

// one-time, read-only WMI probe (first tick, off the start path): 0x28 GTMS 08 through SMM vs direct, and the Linux
// hp-wmi fan/thermal queries this BIOS's ASL does not handle (SMM might): GM 0x10 fan count, GM 0x26 max-fan get,
// READ 0x4C thermal profile.  Results in debug.hpfan.status ("rc" = FRTC: 0 ok, 3/4 = command/type unsupported).
void SMCHPFan::probeWmi() {
	probed = true;
	uint8_t o[128] = {}, z[4] = {}, sel = 0x08;
	uint32_t r1 = 0xFFFFFFFF, r2 = r1, r3 = r1, r4 = r1;
	const bool a = wmpv(1, 0x28, &sel, 1, o, 128, &r1);
	const uint8_t ft = o[2];
	memset(o, 0, sizeof o); const bool b = wmpv(0x20008, 0x10, z, 4, o, 4, &r2); const uint8_t fcnt = o[0];
	memset(o, 0, sizeof o); const bool c = wmpv(0x20008, 0x26, z, 4, o, 4, &r3); const uint8_t fmax = o[0];
	memset(o, 0, sizeof o); const bool d = wmpv(1, 0x4C, z, 4, o, 4, &r4); const uint8_t prof = o[0];
	IOSimpleLockLock(lock);
	snprintf(probeRes, sizeof probeRes, "WMPV 28/08 %s rc 0x%x FTGC 0x%02x | GM10 fancount %s rc 0x%x =%u | GM26 maxget %s rc 0x%x =%u | 4C profile %s rc 0x%x =%u",
	         a ? "ok" : "no", r1, ft, b ? "ok" : "no", r2, fcnt, c ? "ok" : "no", r3, fmax, d ? "ok" : "no", r4, prof);
	IOSimpleLockUnlock(lock);
	IOLog("SMCHPSensors fan: probe %s\n", probeRes);
}

bool SMCHPFan::stmmRaw(uint8_t v) {
	if (!wmiv) return false;
	const uint8_t b[3] = {0x30, 0x01, v};
	if (viaWmi) {   // same STMM sub-command, but through WMPV (SMI first), as HP's own tools issue it
		uint32_t rc = 0;
		const bool ok = wmpv(2, 0x28, b, sizeof b, nullptr, 0, &rc);
		writes++; everWrote = true;
		if (!ok) acpiErr++;
		return ok;
	}
	OSData *arg = OSData::withBytes(b, sizeof b);
	if (!arg) return false;
	OSObject *p[1] = {arg}, *res = nullptr;
	IOReturn r = wmiv->evaluateObject("STMM", &res, p, 1);
	arg->release();
	bool ok = false;
	if (r == kIOReturnSuccess) {
		auto *a = OSDynamicCast(OSArray, res);
		auto *st = a && a->getCount() >= 1 ? OSDynamicCast(OSNumber, a->getObject(0)) : nullptr;
		ok = st && st->unsigned32BitValue() == 0;
	}
	OSSafeReleaseNULL(res);
	writes++; everWrote = true;
	if (!ok) acpiErr++;
	return ok;
}

// SSDT-HPFANTBL \_SB.WMIV.XFTB(arg): arg 0/1 writes EC0.AFAN, anything else only reads; returns AFAN (0x100 = no access)
bool SMCHPFan::xftb(uint32_t arg, uint32_t *out) {
	if (!wmiv) return false;
	OSNumber *n = OSNumber::withNumber((unsigned long long)arg, 32);
	if (!n) return false;
	OSObject *a[1] = {n}, *res = nullptr;
	const IOReturn r = wmiv->evaluateObject("XFTB", &res, a, 1);
	n->release();
	bool ok = false;
	if (r == kIOReturnSuccess) if (auto *v = OSDynamicCast(OSNumber, res)) { *out = v->unsigned32BitValue(); ok = *out <= 0xFF; }
	OSSafeReleaseNULL(res);
	if (arg <= 1) { tblWrites++; tblWrote = true; }
	if (!ok) acpiErr++;
	return ok;
}

// AFAN = v (0 or 1), verified by the read-back XFTB returns.  Writing 1 needs tblOk; writing 0 (the HP default table)
// is always allowed, so a fault or a leftover can be handed back.  A failed 1 turns the table modes off for the boot.
bool SMCHPFan::setTable(uint32_t v, const char *why) {
	if (v && !tblOk) return false;
	uint32_t rb = 0x100;
	const bool ok = xftb(v, &rb) && rb == v;
	IOSimpleLockLock(lock);
	if (rb <= 0xFF) afan = rb;
	if (ok) { if (curTbl != v) { transitions++; tblMis = 0; } curTbl = v; }   // a re-assert keeps the mismatch count
	snprintf(lastEvent, sizeof lastEvent, "fan table %u %s (%s) at %d C, read back 0x%02x", v, ok ? "set" : "FAILED", why, tempC, rb);
	IOSimpleLockUnlock(lock);
	IOLog("SMCHPSensors fan: %s\n", lastEvent);
	if (!ok && v) {
		tblOk = false;
		char f[96]; snprintf(f, sizeof f, "fan table 1 not accepted (read back 0x%x): table modes off", rb); setFault(f);
		setTable(0, "fault");
	}
	publish();
	return ok;
}

// on/off hysteresis on the package temperature: on after upN samples >= on, off after downN samples <= off and minS s on
static void fanHyst(bool &h, int &up, int &down, uint64_t &since, int t, int on, int off, int upN, int downN, int minS, uint64_t now) {
	if (!h) { up = t >= on ? up + 1 : 0; if (up >= upN) { h = true; up = 0; since = now; } return; }
	uint64_t ns = 0; absolutetime_to_nanoseconds(now - since, &ns);
	down = t <= off ? down + 1 : 0;
	if (down >= downN && ns >= (uint64_t)minS * 1000000000ULL) { h = false; down = 0; }
}

// same arithmetic as \_TZ.CTCT, on maxRpm (boot-arg, CTCT(100) or GFSD estimate); 0x10..0xF4
uint32_t SMCHPFan::countFor(int p) const {
	const uint32_t rpm = (uint32_t)p * maxRpm / 100;
	if (!rpm) return 0xF4;
	uint32_t c = (0x3C000 + rpm / 2) / rpm;
	return c < 0x10 ? 0x10 : c > 0xF4 ? 0xF4 : c;
}

int SMCHPFan::floorPct(int t) const {
	if (t < 0) return 100;                       // no temperature: never run below full speed in 5/6
	if (t <= floorC) return minPct;
	if (t >= onC) return 100;
	return minPct + (100 - minPct) * (t - floorC) / (onC - floorC);
}

int SMCHPFan::curvePct(int t) {
	IOSimpleLockLock(lock);
	const int n = curveN; uint8_t ct[kCurveMax], cp[kCurveMax];
	memcpy(ct, curveT, sizeof ct); memcpy(cp, curveP, sizeof cp);
	IOSimpleLockUnlock(lock);
	if (n <= 0 || t < 0) return 100;
	if (t <= ct[0]) return cp[0];
	for (int i = 1; i < n; i++)
		if (t <= ct[i]) return cp[i - 1] + (cp[i] - cp[i - 1]) * (t - ct[i - 1]) / (ct[i] - ct[i - 1]);
	return cp[n - 1];
}

bool SMCHPFan::applyPct(int p, const char *why) {
	if (!controlOk) return false;
	const uint32_t want = countFor(p); uint8_t rb = 0;
	if (!stmmRaw((uint8_t)want) || !gtms(0x08, &rb) || rb != want) {
		char f[96]; snprintf(f, sizeof f, "%d%% write not verified (read back 0x%02x, want 0x%02x): control off", p, rb, want);
		controlOk = false; setFault(f); applyAuto("fault");
		return false;
	}
	IOSimpleLockLock(lock);
	if ((curPct == 100) != (p == 100) || curPct == 0) transitions++;
	curPct = p; curCount = rb; ftgc = rb; mismatch = 0;
	snprintf(lastEvent, sizeof lastEvent, "%d%% (%s) at %d C, count 0x%02x = %u rpm", p, why, tempC, rb, fanCountToRpm(rb));
	IOSimpleLockUnlock(lock);
	IOLog("SMCHPSensors fan: %s\n", lastEvent);
	publish();
	return true;
}

bool SMCHPFan::applyAuto(const char *why) {
	if (!everWrote) { curPct = 0; return true; }   // never touched the EC: nothing to restore
	uint8_t rb = 0;
	// the EC rewrites FTGC with its own target, so after the hand-back any valid count (or 0xFF) is fine
	const bool ok = stmmRaw(0xFF) && gtms(0x08, &rb) && (rb == 0xFF || (rb >= 0x10 && rb <= 0xF4));
	IOSimpleLockLock(lock);
	if (ok) {
		if (curPct) transitions++;
		curPct = 0; curCount = 0xFF; ftgc = 0xFF; restoreFail = 0;
		snprintf(lastEvent, sizeof lastEvent, "EC auto (%s) at %d C", why, tempC);
	} else {
		restoreFail++;
		snprintf(lastEvent, sizeof lastEvent, "EC auto restore FAILED (%s, read back 0x%02x, try %d)", why, rb, restoreFail);
	}
	IOSimpleLockUnlock(lock);
	IOLog("SMCHPSensors fan: %s\n", lastEvent);
	publish();
	return ok;
}

void SMCHPFan::publish() {
	if (!owner) return;
	OSDictionary *d = OSDictionary::withCapacity(14);
	if (!d) return;
	auto num = [&](const char *k, uint64_t v) { if (auto *n = OSNumber::withNumber(v, 32)) { d->setObject(k, n); n->release(); } };
	auto str = [&](const char *k, const char *v) { if (auto *s = OSString::withCString(v)) { d->setObject(k, s); s->release(); } };
	IOSimpleLockLock(lock);
	const int m = mode, cp = curPct; const bool cok = controlOk; const uint32_t tr = transitions, mc = maxCount, bf = bootFtgc, mr = maxRpm;
	char f[96], ev[96]; strlcpy(f, fault, sizeof f); strlcpy(ev, lastEvent, sizeof ev);
	IOSimpleLockUnlock(lock);
	num("Mode", (uint64_t)m); num("TargetPct", (uint64_t)cp); str("State", cp == 0 ? "EC auto" : cp == 100 ? "max" : "manual");
	num("OnC", (uint64_t)onC); num("OffC", (uint64_t)offC); num("Transitions", tr); num("MaxCount", mc); num("MaxRPM", mr);
	num("BootFTGC", bf); num("FanTable", curTbl); num("AFAN", afan); str("ControlOK", cok ? "yes" : "no"); str("Fault", f); str("LastEvent", ev);
	owner->setProperty("FanControl", d);
	d->release();
}

void SMCHPFan::schedule(uint32_t ms) {
	if (!timer) return;
	uint64_t iv = 0, lw = 0;
	nanoseconds_to_absolutetime((uint64_t)ms * 1000000ULL, &iv);
	nanoseconds_to_absolutetime((uint64_t)ms * 250000ULL, &lw);          // 25 % leeway: coalesced with other timers
	timer->setTimeout(kIOTimeOptionsWithLeeway, iv, lw);
}

void SMCHPFan::tick() {
	if (suspended) return;
	ticks++;
	if (probeWanted && !probed) probeWmi();
	const uint64_t now = mach_absolute_time();
	const int want = (int)reqMode;
	if (want != mode) {
		IOSimpleLockLock(lock);
		if (want == kModeTest) {
			if (mode != kModeTest) prevMode = mode;
			nanoseconds_to_absolutetime(60ULL * 1000000000ULL, &testUntil); testUntil += now;
		}
		mode = want; upCnt = downCnt = lowerCnt = 0;
		snprintf(lastEvent, sizeof lastEvent, "mode -> %d", want);
		IOSimpleLockUnlock(lock);
		IOLog("SMCHPSensors fan: %s\n", lastEvent);
	}
	if (mode == kModeTest && now >= testUntil) {     // the test override always ends by itself
		OSCompareAndSwap((UInt32)kModeTest, (UInt32)prevMode, (volatile UInt32 *)&reqMode);
		mode = prevMode;
	}
	if (reqRestore) {   // explicit "mode 0" from root: write FTGC = 0xFF even if this boot never wrote (crash leftover)
		reqRestore = 0; everWrote = true;
		applyAuto("user request");
		if (bootAfan <= 0xFF) setTable(0, "user request");   // also clears a table-1 leftover from a crashed boot
	}
	int t = -1;
	const bool tok = readTemp(&t);
	// EC reads: every tick while we hold a target, near the threshold, or in 3..6; otherwise every 5th tick (10 s)
	const bool active = mode != kModeOff;
	const bool near = active && (curPct || mode >= kModeTest || (tok && t >= onC - 5) || (ticks % 5) == 1);
	uint8_t fc = 0, fr = 0, pc = 0;
	bool gotT = false, gotR = false, gotP = false;
	if (near) {
		gotT = gtms(0x08, &fc);
		gotR = gtms(0x07, &fr);
		if ((ticks % 5) == 1 && gfsdBoot) gotP = gtms(0x03, nullptr, &pc);   // GFSD divides by AMFR: only if it worked at start
	}
	IOSimpleLockLock(lock);
	if (tok) { tempC = t; if (t > tempMax) tempMax = t; }
	if (gotT) ftgc = fc;
	if (gotR) frdc = fr;
	if (gotP) pct = pc;
	IOSimpleLockUnlock(lock);

	// over-temperature state (hysteresis), used by modes 2, 5, 6
	if (tok) {
		fanHyst(hot, upCnt, downCnt, lastHotAt, t, onC, offC, upN, downN, minOnS, now);
		fanHyst(tblHot, tblUp, tblDown, tblHotAt, t, tblOn, tblOff, 2, 3, tblMinS, now);
	} else if (mode == kModeManual || mode == kModeCurve) hot = true;       // no temperature in 5/6: be safe
	else if (mode == kModeTable) tblHot = true;                             // no temperature in 7: performance table

	// 1.2.0 EC fan table: 1 while hot (7) or always (8); 0 otherwise.  The EC may not change AFAN behind us: re-assert
	// twice, then fault and hand back table 0.
	const uint32_t wantTbl = tblOk && (mode == kModeTableOn || (mode == kModeTable && tblHot)) ? 1 : 0;
	// monitor (1) never writes: the block runs only in 7/8 or after this boot wrote AFAN (then it hands table 0 back)
	if (mode >= kModeTable || tblWrote) {
		uint32_t rb = 0x100;
		const bool rok = (mode >= kModeTable || curTbl) && xftb(0xFF, &rb);
		if (rok) { IOSimpleLockLock(lock); afan = rb; IOSimpleLockUnlock(lock); }
		if (wantTbl != curTbl) setTable(wantTbl, mode == kModeTableOn ? "table-on" : wantTbl ? "hot" : "cool/mode");
		else if (tblOk && rok && rb != curTbl) {   // EC changed it, or a table-1 leftover from a crashed boot (curTbl 0)
			if (++tblMis >= 3) { tblOk = false; setFault("EC keeps changing AFAN: table modes off"); setTable(0, "fault"); }
			else setTable(curTbl, "re-assert");
		} else if (rok && rb == curTbl) tblMis = 0;
	}

	int wantPct = 0;
	switch (mode) {
	case kModeAuto: wantPct = hot ? 100 : 0; break;
	case kModeTest: case kModeMax: wantPct = 100; break;
	case kModeManual: case kModeCurve: {
		int base;
		if (mode == kModeManual) {
			const int rt = (int)reqTarget;
			base = rt >= 500 ? (maxRpm ? (int)((uint32_t)rt * 100 / maxRpm) : 100) : rt;
		} else base = curvePct(t);
		if (base > 100) base = 100;
		const int fl = floorPct(tok ? t : -1);
		wantPct = hot ? 100 : (base > fl ? base : fl);
		wantPct = ((wantPct + 4) / 5) * 5;          // 5 % steps: fewer EC writes
		if (wantPct < minPct) wantPct = minPct;
		if (wantPct > 100) wantPct = 100;
		break;
	}
	default: wantPct = 0; break;                     // off / monitor: EC auto
	}
	// decreases (but never to EC auto when leaving a mode) are applied only after downN consecutive lower requests
	if (wantPct && curPct && wantPct < curPct && !(mode != kModeManual && mode != kModeCurve)) {
		lowerCnt = wantPct == wantLast || lowerCnt == 0 ? lowerCnt + 1 : 1;
		wantLast = wantPct;
		if (lowerCnt < downN) wantPct = curPct;
	} else lowerCnt = 0;
	if (wantPct == curPct) lowerCnt = 0;

	if (wantPct && wantPct != curPct) {
		if (controlOk) applyPct(wantPct, mode == kModeAuto ? "over temperature" : mode == kModeTest ? "test" : mode == kModeMax ? "max" :
		                         hot ? "over temperature" : mode == kModeManual ? "manual" : "curve");
	} else if (!wantPct && (curPct || restoreFail)) {
		if (restoreFail < 30) applyAuto(mode == kModeAuto ? "below off threshold" : "mode");
	} else if (curPct && gotT && fc != curCount) {
		// the EC (or anyone) changed FTGC while we hold a target: re-assert at most twice, then give up and restore
		if (++mismatch >= 3) { controlOk = false; setFault("EC keeps overriding FTGC: control off"); applyAuto("fault"); }
		else { reasserts++; stmmRaw((uint8_t)curCount); }
	} else if (curPct && gotT) mismatch = 0;

	// poll only while mode >= 1 (or a restore is pending); mode 0 idles until a sysctl write kicks the timer
	if (mode != kModeOff || curPct || curTbl || (restoreFail && restoreFail < 30) || reqRestore) schedule(pollMs);
}

void SMCHPFan::quiesce(const char *why) {
	suspended = true;
	if (timer) timer->cancelTimeout();
	if (curPct || restoreFail) applyAuto(why);
	if (curTbl) setTable(0, why);
}

void SMCHPFan::shutdown(const char *why) {
	if (!wl) return;
	wl->runAction([](OSObject *o, void *a, void *, void *, void *) -> IOReturn {
		static_cast<SMCHPFan *>(o)->quiesce(static_cast<const char *>(a));
		return kIOReturnSuccess;
	}, this, (void *)why);
}

IOReturn SMCHPFan::sleepHandler(void *target, void *, UInt32 msg, IOService *, void *arg, vm_size_t) {
	auto *f = static_cast<SMCHPFan *>(target);
	auto *note = static_cast<sleepWakeNote *>(arg);
	switch (msg) {
	case kIOMessageCanSystemSleep:
		if (note) { note->returnValue = 0; acknowledgeSleepWakeNotification(note->powerRef); }
		return kIOReturnSuccess;
	case kIOMessageSystemWillSleep:
		if (f) f->shutdown("sleep");                    // EC auto + stop polling before the platform sleeps
		if (note) { note->returnValue = 0; acknowledgeSleepWakeNotification(note->powerRef); }
		return kIOReturnSuccess;
	case kIOMessageSystemWillNotSleep:
	case kIOMessageSystemHasPoweredOn:
		if (f && f->wl) f->wl->runAction([](OSObject *o, void *, void *, void *, void *) -> IOReturn {
			auto *s = static_cast<SMCHPFan *>(o);
			if (s->suspended) { s->suspended = false; s->upCnt = s->downCnt = s->lowerCnt = 0; s->hot = false; s->tblUp = s->tblDown = 0; s->tblHot = false; s->schedule(10000); }
			return kIOReturnSuccess;
		}, f);
		return kIOReturnSuccess;
	default:
		return kIOReturnUnsupported;
	}
}

IOReturn SMCHPFan::haltHandler(void *target, void *, UInt32 msg, IOService *, void *, vm_size_t) {
	auto *f = static_cast<SMCHPFan *>(target);
	if (msg != kIOMessageSystemWillPowerOff && msg != kIOMessageSystemWillRestart) return kIOReturnUnsupported;
	if (f) f->shutdown("shutdown/restart");
	return kIOReturnSuccess;
}

// ---- VirtualSMC keys (fan 0) --------------------------------------------------------------------------------------
class HpFanKey : public VirtualSMCValue {
	int kind;   // 1 F0Mn, 2 F0Mx, 3 F0Tg, 4 F0Md, 5 FS!, 6 F0Ac
protected:
	SMC_RESULT readAccess() override {
		auto *f = gFan;
		uint32_t v = 0; int cp = 0, m = 0; uint32_t mr = 0, cc = 0xFF, fr = 0;
		if (f) { IOSimpleLockLock(f->lock); cp = f->curPct; m = f->mode; mr = f->maxRpm; cc = f->curCount; fr = f->frdc; IOSimpleLockUnlock(f->lock); }
		const bool manual = m == SMCHPFan::kModeManual || m == SMCHPFan::kModeMax || m == SMCHPFan::kModeTest || m == SMCHPFan::kModeCurve;
		switch (kind) {
		case 1: v = f ? mr * (uint32_t)f->minPct / 100 : 0; break;
		case 2: v = mr; break;
		case 3: v = cp ? fanCountToRpm(cc) : fanCountToRpm(fr); break;
		case 6: v = fanCountToRpm(fr); break;
		case 4: *reinterpret_cast<uint8_t *>(data) = manual ? 1 : 0; return SmcSuccess;
		case 5: { uint8_t *b = reinterpret_cast<uint8_t *>(data); b[0] = 0; b[1] = manual ? 1 : 0; return SmcSuccess; }
		}
		if (v > 16383) v = 16383;
		*reinterpret_cast<uint16_t *>(data) = VirtualSMCAPI::encodeIntFp(SmcKeyTypeFpe2, (uint16_t)v);
		return SmcSuccess;
	}
	SMC_RESULT update(const SMC_DATA *src) override {
		VirtualSMCValue::update(src);
		auto *f = gFan;
		if (!f) return SmcSuccess;
		const int m = (int)f->reqMode;
		OSIncrementAtomic(&f->smcWrites);
		if (m < SMCHPFan::kModeAuto) return SmcSuccess;      // off / monitor: SMC writes are ignored
		// 1.2.2: a table mode root chose (7/8: EC curve choice, no fan writes) outranks fan apps; their manual
		// requests selected mode 5 and its first 100 % write failed verification on this EC (12-20 03:16).
		if (f->rootMode == SMCHPFan::kModeTable || f->rootMode == SMCHPFan::kModeTableOn) return SmcSuccess;
		// 1.2.1: an app's "automatic" goes back to the mode root chose (debug.hpfan.mode), not the boot mode, so fan
		// apps that rewrite F0Md/F0Mn every few seconds (iStat Menus) no longer undo mode 7/8. An app's manual request
		// is only taken when manual control can work (controlOk: known max rpm); otherwise it would select mode 5,
		// which cannot act, and leave the EC on its default table.
		const int back = f->rootMode >= SMCHPFan::kModeAuto ? f->rootMode : f->bootMode;
		const int manual = f->controlOk ? (int)SMCHPFan::kModeManual : m;
		switch (kind) {
		case 3: case 1: {   // target (or "minimum") rpm -> manual target; F0Mn only counts when above the default minimum
			const uint32_t rpm = VirtualSMCAPI::decodeIntFp(SmcKeyTypeFpe2, *reinterpret_cast<const uint16_t *>(src));
			if (kind == 1 && f->maxRpm && rpm <= f->maxRpm * (uint32_t)f->minPct / 100) { f->reqMode = back; break; }
			f->smcTgRpm = (SInt32)rpm; f->reqTarget = (SInt32)(rpm < 500 ? 500 : rpm);
			if (kind == 1) f->reqMode = manual;
			else if (f->reqMode == SMCHPFan::kModeManual) {}  // already manual: new target only
			break;
		}
		case 4: f->reqMode = src[0] ? manual : back;
		        if (src[0] && f->smcTgRpm) f->reqTarget = f->smcTgRpm; break;
		case 5: f->reqMode = (src[1] & 1) ? manual : back;
		        if ((src[1] & 1) && f->smcTgRpm) f->reqTarget = f->smcTgRpm; break;
		}
		return SmcSuccess;   // applied by the 2 s workloop tick (no ACPI from SMC context)
	}
public:
	explicit HpFanKey(int k) : kind(k) {}
};

void SMCHPFan::addSmcKeys(VirtualSMCAPI::KeyStorage &data) {
	const SMC_KEY_ATTRIBUTES rw = SMC_KEY_ATTRIBUTE_WRITE | SMC_KEY_ATTRIBUTE_READ;
	if (smcAc) {
		VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','N','u','m'), data,
			VirtualSMCAPI::valueWithUint8(1, nullptr, SMC_KEY_ATTRIBUTE_CONST | SMC_KEY_ATTRIBUTE_READ));
		VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','0','A','c'), data, VirtualSMCAPI::valueWithFp(0, SmcKeyTypeFpe2, new HpFanKey(6)));
	}
	VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','0','M','n'), data, VirtualSMCAPI::valueWithFp(0, SmcKeyTypeFpe2, new HpFanKey(1), rw));
	VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','0','M','x'), data, VirtualSMCAPI::valueWithFp(0, SmcKeyTypeFpe2, new HpFanKey(2)));
	VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','0','T','g'), data, VirtualSMCAPI::valueWithFp(0, SmcKeyTypeFpe2, new HpFanKey(3), rw));
	VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','0','M','d'), data, VirtualSMCAPI::valueWithUint8(0, new HpFanKey(4), rw));
	VirtualSMCAPI::addKey(SMC_MAKE_IDENTIFIER('F','S','!',' '), data, VirtualSMCAPI::valueWithUint16(0, new HpFanKey(5), rw));
}

SMCHPFan *SMCHPFan::create(IOService *own) {
	int dummy = 0;
	const int bm = fanArg("smchpfan", 0, 0, 8);
	if (bm == 0 || bm == kModeTest) return nullptr;
	if (PE_parse_boot_argn("-smchpfanoff", &dummy, sizeof dummy)) { IOLog("SMCHPSensors fan: off (-smchpfanoff)\n"); return nullptr; }
	auto *f = new SMCHPFan;
	if (!f || !f->init()) { OSSafeReleaseNULL(f); return nullptr; }
	f->owner = own;
	f->bootMode = bm;
	f->onC = fanArg("smchpfanon", 75, 55, 95);
	f->offC = fanArg("smchpfanoff", 70, 40, 93);
	if (f->offC > f->onC - 2) f->offC = f->onC - 5;
	f->upN = fanArg("smchpfanup", 1, 1, 10);
	f->downN = fanArg("smchpfandown", 3, 1, 30);
	f->minOnS = fanArg("smchpfanmin", 10, 0, 300);
	f->floorC = fanArg("smchpfanfloor", 60, 35, 90);
	if (f->floorC >= f->onC) f->floorC = f->onC - 10;
	f->minPct = fanArg("smchpfanminpct", 30, 20, 100);
	f->reqTarget = fanArg("smchpfantarget", 60, 0, 100);
	f->force = PE_parse_boot_argn("-smchpfanforce", &dummy, sizeof dummy);
	f->smcAc = fanArg("smchpfanac", 0, 0, 1) == 1;
	f->viaWmi = fanArg("smchpfanwmi", 0, 0, 1) == 1;
	f->probeWanted = f->viaWmi || fanArg("smchpfanprobe", 0, 0, 1) == 1;
	f->tblOn = fanArg("smchpfantblon", 85, 60, 100);
	f->tblOff = fanArg("smchpfantbloff", 75, 40, 98);
	if (f->tblOff > f->tblOn - 2) f->tblOff = f->tblOn - 5;
	f->tblMinS = fanArg("smchpfantblmin", 30, 0, 600);
	f->curveN = fanParseCurve("50:30,60:45,68:70,75:100", f->curveT, f->curveP);
	f->lock = IOSimpleLockAlloc();
	uint64_t tt = 0;
	if (rdmsr64c(0x1A2, &tt)) { const uint32_t tj = (uint32_t)(tt >> 16) & 0xFF; if (tj >= 80 && tj <= 115) f->tjMax = tj; }
	f->wmiv = fanFindAcpi("WMIV");
	f->cpuz = fanFindAcpi("CPUZ");
	uint8_t b = 0;
	if (f->gtms(0x08, &b)) f->bootFtgc = f->ftgc = b;
	uint8_t fr = 0; if (f->gtms(0x07, &fr)) f->frdc = fr;
	// 1.2.0 fan table: read-only XFTB(0xFF); table modes only with the SSDT present and a known boot value (0 or 1)
	uint32_t af = 0x100;
	if (!f->xftb(0xFF, &af)) strlcpy(f->tblWhy, "XFTB missing or EC not ready (SSDT-HPFANTBL loaded?)", sizeof f->tblWhy);
	else {
		f->bootAfan = f->afan = af;
		// curTbl stays 0: a boot value of 1 (leftover) is put back to 0 by the first tick in 7/8 (re-assert path)
		if (af <= 1 || f->force) { f->tblOk = true; strlcpy(f->tblWhy, "ok", sizeof f->tblWhy); }
		else snprintf(f->tblWhy, sizeof f->tblWhy, "boot AFAN 0x%02x is not 0/1 (unknown BIOS value)", af);
	}
	// max rpm (100 %): boot-arg, else \_TZ.CTCT(100), else AMFR estimated from GFSD (= rpm*100/AMFR) and FRDC
	uint32_t c100 = 0, est = 0;
	const uint32_t argRpm = (uint32_t)fanArg("smchpfanmaxrpm", 0, 2000, 12000);
	const bool ctOk = (f->wmiv || f->cpuz) && f->ctct(100, &c100) && c100 >= 0x10 && c100 <= 0x60;
	const uint32_t rpmNow = fanCountToRpm(f->frdc);
	const bool gfOk = f->gtms(0x03, nullptr, &f->gfsdBoot) && f->gfsdBoot >= 20 && f->gfsdBoot <= 100 && rpmNow >= 1000;
	if (gfOk) est = rpmNow * 100 / f->gfsdBoot;
	if (argRpm) { f->maxRpm = argRpm; f->maxSrc = 1; }
	else if (ctOk) { f->maxRpm = fanCountToRpm(c100); f->maxSrc = 2; }
	else if (gfOk && est >= 2560 && est <= 12000) { f->maxRpm = est; f->maxSrc = 3; }
	f->maxCount = f->maxSrc ? f->countFor(100) : 0;
	char why[96] = "";
	if (!f->lock) snprintf(why, sizeof why, "no lock");
	else if (!f->wmiv) snprintf(why, sizeof why, "\\_SB.WMIV not found");
	else if (!f->maxSrc) snprintf(why, sizeof why, "no max rpm: CTCT rc 0x%x/0x%x, GFSD %u%% (set smchpfanmaxrpm=)",
	                              f->ctctRc[0], f->ctctRc[1], f->gfsdBoot);
	else if (f->maxCount < 0x10 || f->maxCount > 0x60) snprintf(why, sizeof why, "max count 0x%x out of 0x10..0x60", f->maxCount);
	else if (f->bootFtgc > 0xFF) snprintf(why, sizeof why, "GTMS(0x08) read failed (ECRG 0?)");
	else if (f->bootFtgc != 0xFF && (f->bootFtgc < 0x10 || f->bootFtgc > 0xF4) && !f->force)
		snprintf(why, sizeof why, "boot FTGC 0x%02x is neither 0xFF nor a valid count", f->bootFtgc);
	f->controlOk = why[0] == 0;
	if (!f->controlOk) strlcpy(f->fault, why, sizeof f->fault);
	f->mode = f->bootMode;
	f->reqMode = f->mode;
	IOLog("SMCHPSensors fan: mode %d on %d C off %d C up %d down %d min %d s floor %d C/%d%% | WMIV %s CPUZ %s TjMax %u | "
	      "max %u rpm (src %d, CTCT rc 0x%x/0x%x, GFSD %u%%) count 0x%x, boot FTGC 0x%x FRDC 0x%x | control %s%s%s | table on %d off %d C, boot AFAN 0x%x: %s\n", f->mode, f->onC, f->offC, f->upN, f->downN,
	      f->minOnS, f->floorC, f->minPct, f->wmiv ? "yes" : "no", f->cpuz ? "yes" : "no", f->tjMax, f->maxRpm, f->maxSrc,
	      f->ctctRc[0], f->ctctRc[1], f->gfsdBoot, f->maxCount,
	      f->bootFtgc, f->frdc, f->controlOk ? "ready" : "DISABLED: ", f->controlOk ? "" : why, f->force ? " (forced)" : "",
	      f->tblOn, f->tblOff, f->bootAfan, f->tblWhy);
	if (!f->lock || !f->wmiv) { f->release(); return nullptr; }
	f->wl = IOWorkLoop::workLoop();
	f->timer = IOTimerEventSource::timerEventSource(f, [](OSObject *o, IOTimerEventSource *) {
		if (auto *s = OSDynamicCast(SMCHPFan, o)) s->tick();
	});
	if (!f->wl || !f->timer || f->wl->addEventSource(f->timer) != kIOReturnSuccess) { f->release(); return nullptr; }
	f->sleepNotifier = registerSleepWakeInterest(sleepHandler, f);
	f->haltNotifier = registerPrioritySleepWakeInterest(haltHandler, f);
	f->publish();
	f->schedule(5000);
	return f;
}

// ---- sysctl debug.hpfan.{status,mode,target,curve} ----------------------------------------------------------------
SYSCTL_NODE(_debug, OID_AUTO, hpfan, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "SMCHPSensors HP fan control");

static int hpfanStatus SYSCTL_HANDLER_ARGS {
	char b[1200];
	auto f = gFan;
	if (!f) { int n = snprintf(b, sizeof b, "fan module off (boot-arg smchpfan=1|2|4|5|6|7|8 enables it; -smchpfanoff kills it)"); return SYSCTL_OUT(req, b, (size_t)n + 1); }
	IOSimpleLockLock(f->lock);
	const int m = f->mode, t = f->tempC, tm = f->tempMax, cp = f->curPct, rt = (int)f->reqTarget; const bool cok = f->controlOk, su = f->suspended, hot = f->hot;
	const uint32_t fc = f->ftgc, fr = f->frdc, pc = f->pct, mc = f->maxCount, mr = f->maxRpm, bf = f->bootFtgc, tr = f->transitions,
	               tk = f->ticks, ae = f->acpiErr, te = f->tempErr, wr = f->writes, ra = f->reasserts, sw = (uint32_t)f->smcWrites;
	const int rf = f->restoreFail;
	const uint64_t r1b1 = f->raw1B1;
	char ft[96], ev[96], pr[200]; strlcpy(ft, f->fault, sizeof ft); strlcpy(ev, f->lastEvent, sizeof ev); strlcpy(pr, f->probeRes, sizeof pr);
	IOSimpleLockUnlock(f->lock);
	static const char *srcs[] = {"none", "boot-arg", "CTCT(100)", "GFSD estimate"};
	static const char *names[] = {"off", "monitor", "auto", "test-max-60s", "max", "manual", "curve", "table", "table-on"};
	IOSimpleLockLock(f->lock);
	const uint32_t af = f->afan, ba = f->bootAfan, ct = f->curTbl, tw = f->tblWrites; const bool th = f->tblHot, tok = f->tblOk;
	char tw2[64]; strlcpy(tw2, f->tblWhy, sizeof tw2);
	IOSimpleLockUnlock(f->lock);
	const int n = snprintf(b, sizeof b, "SMCHPSensors fan %s | mode %d %s%s | target %s%d%% | pkg %d C (max %d)%s on %d off %d floor %d C/%d%% | "
	      "FTGC 0x%02x (%s%u rpm) FRDC 0x%02x = %u rpm, GFSD %u%% | max 0x%02x = %u rpm (%s; CTCT rc 0x%x/0x%x), boot FTGC 0x%02x | "
	      "1B1 0x%llx TjMax %u | manual req %d%s | control %s | "
	      "transitions %u writes %u reasserts %u restoreFail %d smcWrites %u | ticks %u acpiErr %u tempErr %u | fault: %s | last: %s | "
	      "write path %s | probe: %s | table %u (AFAN 0x%02x, boot 0x%02x)%s on %d off %d C, writes %u, %s",
	      xStringify(MODULE_VERSION), m, (m >= 0 && m < SMCHPFan::kModeCount) ? names[m] : "?", su ? " SUSPENDED" : "",
	      cp ? "" : "EC auto ", cp, t, tm, hot ? " HOT" : "", f->onC, f->offC, f->floorC, f->minPct, fc, fc == 0xFF ? "hand-back value, " : "target ",
	      fanCountToRpm(fc), fr, fanCountToRpm(fr), pc, mc, mr, srcs[f->maxSrc & 3], f->ctctRc[0], f->ctctRc[1], bf, r1b1, f->tjMax, rt, rt >= 500 ? " rpm" : " %", cok ? "ok" : "off",
	      tr, wr, ra, rf, sw, tk, ae, te, ft, ev, f->viaWmi ? "WMPV (SMI)" : "direct STMM", pr,
	      ct, af & 0x1FF, ba & 0x1FF, th ? " HOT" : "", f->tblOn, f->tblOff, tw, tok ? "table ok" : tw2);
	return SYSCTL_OUT(req, b, (size_t)n + 1);
}
SYSCTL_PROC(_debug_hpfan, OID_AUTO, status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, hpfanStatus, "A", "fan status");

static int hpfanMode SYSCTL_HANDLER_ARGS {
	int v = gFan ? (int)gFan->reqMode : -1;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (!gFan) return ENODEV;
	if (v < 0 || v >= SMCHPFan::kModeCount) return EINVAL;
	if (v == SMCHPFan::kModeOff) gFan->reqRestore = 1;
	gFan->rootMode = v;
	gFan->reqMode = v;
	gFan->schedule(50);
	return 0;
}
SYSCTL_PROC(_debug_hpfan, OID_AUTO, mode, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, hpfanMode, "I",
            "0 off, 1 monitor, 2 auto(max >= on C), 3 test max 60 s, 4 max, 5 manual, 6 curve, 7 EC table 1 when hot, 8 EC table 1");

static int hpfanTarget SYSCTL_HANDLER_ARGS {
	int v = gFan ? (int)gFan->reqTarget : -1;
	int err = sysctl_handle_int(oidp, &v, 0, req);
	if (err || !req->newptr) return err;
	if (!gFan) return ENODEV;
	if (v < 0 || (v > 100 && v < 500) || v > 16000) return EINVAL;
	gFan->reqTarget = v;
	gFan->schedule(50);
	return 0;
}
SYSCTL_PROC(_debug_hpfan, OID_AUTO, target, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, hpfanTarget, "I",
            "manual target: 0..100 = percent of max rpm, >= 500 = rpm (floor and over-temperature override still apply)");

static int hpfanCurve SYSCTL_HANDLER_ARGS {
	char b[128] = "";
	int n = 0;
	auto f = gFan;
	if (f) {
		IOSimpleLockLock(f->lock);
		for (int i = 0; i < f->curveN && n < (int)sizeof b - 10; i++)
			n += snprintf(b + n, sizeof b - (size_t)n, "%s%u:%u", i ? "," : "", f->curveT[i], f->curveP[i]);
		IOSimpleLockUnlock(f->lock);
	}
	int err = SYSCTL_OUT(req, b, strlen(b) + 1);
	if (err || !req->newptr) return err;
	if (!f) return ENODEV;
	char in[128] = "";
	const size_t len = req->newlen < sizeof in - 1 ? req->newlen : sizeof in - 1;
	if ((err = SYSCTL_IN(req, in, len))) return err;
	in[len] = 0;
	uint8_t t[SMCHPFan::kCurveMax], p[SMCHPFan::kCurveMax];
	const int c = fanParseCurve(in, t, p);
	if (c <= 0) return EINVAL;
	IOSimpleLockLock(f->lock);
	f->curveN = c; memcpy(f->curveT, t, sizeof t); memcpy(f->curveP, p, sizeof p);
	IOSimpleLockUnlock(f->lock);
	return 0;
}
SYSCTL_PROC(_debug_hpfan, OID_AUTO, curve, CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, hpfanCurve, "A",
            "curve for mode 6: \"t:pct,...\" ascending, max 8 points (floor + override still apply)");
