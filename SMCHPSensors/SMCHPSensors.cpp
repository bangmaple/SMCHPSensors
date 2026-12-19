//  SMCHPSensors: extra VirtualSMC sensors for the HP ProBook 4 G1i (Arrow Lake) with a real source only.
//  Read-only: rdmsr_carefully on the timer's current CPU, no MSR is written, no cross-CPU calls.
//    PSYS  flt  W  platform power: MSR 0x64D PLATFORM_ENERGY_STATUS delta x MSR 0x606 energy unit (only if the counter moves)
//    VCAC  flt  V  CPU core voltage: MSR 0x198 IA32_PERF_STATUS bits 47:32 / 8192, highest value seen in the last 2 s
//                  over the CPUs the timer ran on (SMCProcessor owns VC0C and reads 0 on CPU 0)
//    VG0C  flt  V  GPU (GT) voltage: debug.xegfxaccel_gpu_vgt_mv from XeGfxAccel >= 0.1.5 (GEN12_RPSTAT1, published there
//                  only after its plausibility gate); 0 while the accelerator has no plausible value
//  -smchpprobe (one boot, diagnostic): also registers candidate Apple sensor keys that do not exist here, each
//  returning 0, and counts reads, to find out which keys a monitoring app (iStat Menus' model recipe) asks for.
//  Status (no root, no MSR access in the handler): sysctl debug.smchps_status.  Off: -smchpoff.
//  1.1.0-1.2.0: optional HP fan control (SMCHPFan.inc), only with boot-arg smchpfan=1|2|4|5|6|7|8 (7/8 = EC fan table, 1.2.0): status sysctl debug.hpfan.status,
//  root controls debug.hpfan.{mode,target,curve}, SMC F0Mn/F0Mx/F0Tg/F0Md/FS!.  Without smchpfan: behaves like 1.0.1
//  (plus an inert debug.hpfan node).
//  1.0.2 (cherry-picked into 1.1.1 from kext-audit 7a8dd170): the 1 s sampling timer runs only while one of our keys was
//  read in the last 30 s (kIdleStopMs); the first read after a pause restarts it through a thread_call (safe from any
//  context) and returns the last value.  1.0.1 kept it firing every second forever, also in Deep Idle, with no reader.
//  -smchpalways = old behaviour (timer always on).  The fan module's own 2 s timer is separate (SMCHPFan.inc).
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOLib.h>
#include <sys/sysctl.h>
#include <libkern/libkern.h>
#include <kern/thread_call.h>
#include <Headers/kern_util.hpp>
#include <VirtualSMCSDK/kern_vsmcapi.hpp>

extern "C" int rdmsr_carefully(uint32_t msr, uint32_t *lo, uint32_t *hi);
extern "C" int cpu_number(void);
extern "C" int sysctlbyname(const char *, void *, size_t *, void *, size_t);

static bool rdmsr64c(uint32_t msr, uint64_t *v) {
	uint32_t lo = 0, hi = 0;
	if (rdmsr_carefully(msr, &lo, &hi) != 0) return false;
	*v = ((uint64_t)hi << 32) | lo;
	return true;
}

class SMCHPSensors;
static SMCHPSensors *gSelf;

struct HpKey { SMC_KEY key; const char *name; volatile SInt32 reads; int kind; };  // kind 0 probe, 1 PSYS, 2 VCAC, 3 VG0C
static HpKey gKeys[] = {
	{SMC_MAKE_IDENTIFIER('P','S','Y','S'), "PSYS", 0, 1},
	{SMC_MAKE_IDENTIFIER('V','C','A','C'), "VCAC", 0, 2},
	{SMC_MAKE_IDENTIFIER('V','G','0','C'), "VG0C", 0, 3},
	// probe candidates (voltage, power, current) that no other plugin publishes on this machine
	{SMC_MAKE_IDENTIFIER('V','C','1','C'), "VC1C", 0, 0}, {SMC_MAKE_IDENTIFIER('V','C','S','C'), "VCSC", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','G','0','R'), "VG0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','M','0','R'), "VM0R", 0, 0}, {SMC_MAKE_IDENTIFIER('V','N','0','C'), "VN0C", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','P','0','R'), "VP0R", 0, 0}, {SMC_MAKE_IDENTIFIER('V','P','0','C'), "VP0C", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','S','0','C'), "VS0C", 0, 0}, {SMC_MAKE_IDENTIFIER('V','5','S','N'), "V5SN", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','R','3','R'), "VR3R", 0, 0}, {SMC_MAKE_IDENTIFIER('V','B','A','T'), "VBAT", 0, 0},
	{SMC_MAKE_IDENTIFIER('V','H','0','5'), "VH05", 0, 0}, {SMC_MAKE_IDENTIFIER('V','C','8','M'), "VC8M", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','G','0','R'), "PG0R", 0, 0}, {SMC_MAKE_IDENTIFIER('P','G','T','R'), "PGTR", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','M','0','R'), "PM0R", 0, 0}, {SMC_MAKE_IDENTIFIER('P','M','T','R'), "PMTR", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','N','0','R'), "PN0R", 0, 0}, {SMC_MAKE_IDENTIFIER('P','H','0','2'), "PH02", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','Z','0','E'), "PZ0E", 0, 0}, {SMC_MAKE_IDENTIFIER('P','Z','0','R'), "PZ0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','D','B','R'), "PDBR", 0, 0}, {SMC_MAKE_IDENTIFIER('P','B','0','R'), "PB0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','C','P','L'), "PCPL", 0, 0}, {SMC_MAKE_IDENTIFIER('P','O','0','R'), "PO0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('P','H','P','C'), "PHPC", 0, 0}, {SMC_MAKE_IDENTIFIER('P','P','0','R'), "PP0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('I','C','0','R'), "IC0R", 0, 0}, {SMC_MAKE_IDENTIFIER('I','C','0','C'), "IC0C", 0, 0},
	{SMC_MAKE_IDENTIFIER('I','G','0','R'), "IG0R", 0, 0}, {SMC_MAKE_IDENTIFIER('I','M','0','R'), "IM0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('I','N','0','R'), "IN0R", 0, 0}, {SMC_MAKE_IDENTIFIER('I','B','0','R'), "IB0R", 0, 0},
	{SMC_MAKE_IDENTIFIER('I','P','B','R'), "IPBR", 0, 0}, {SMC_MAKE_IDENTIFIER('I','D','0','C'), "ID0C", 0, 0},
};
static constexpr size_t kKeyCount = sizeof(gKeys) / sizeof(gKeys[0]);
static constexpr uint64_t kIdleStopMs = 30000;  // 1.0.2: stop sampling this long after the last key read
static volatile uint64_t gLastReadAbs = 0;       // mach_absolute_time of the last key read
static volatile SInt32 gTimerRunning = 0;        // 1 while the timer is armed or its action runs
static bool gAlways = false;                     // -smchpalways
static thread_call_t gKick = nullptr;
static volatile SInt32 gRestarts = 0, gIdleStops = 0;

class HpValue : public VirtualSMCValue {
	size_t idx;
protected:
	SMC_RESULT readAccess() override;
public:
	explicit HpValue(size_t i) : idx(i) {}
};

class SMCHPSensors : public IOService {
	OSDeclareDefaultStructors(SMCHPSensors)
public:
	IOWorkLoop *workloop {nullptr};
	IOTimerEventSource *timer {nullptr};
	IONotifier *vsmcNotifier {nullptr};
	IOSimpleLock *lock {nullptr};
	VirtualSMCAPI::Plugin vsmcPlugin { xStringify(PRODUCT_NAME), parseModuleVersion(xStringify(MODULE_VERSION)), VirtualSMCAPI::Version };
	// state (under lock)
	bool psysOk {false}, voltOk {false}, probe {false};
	uint32_t energyUnitBits {0}, psysLast {0}, psysErr {0}, voltErr {0};
	uint64_t psysT0 {0};
	float psysW {0}, voltV {0}, voltMaxSeen {0};
	float voltRecent[2] {};           // max over the current and previous second
	uint32_t voltZero {0}, voltNonZero {0}, ticks {0};
	uint64_t voltRawLast {0}; int voltCpuLast {-1};
	uint64_t cpuSeenMask {0}, cpuNonZeroMask {0};
	uint16_t cpuMv[64] {};            // last MSR 0x198 voltage per CPU, mV
	float gpuV {0}; int gpuSrc {-1};  // VG0C value; gpuSrc: -1 sysctl absent, 0 present but 0, 1 value

	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	void tick();
	static bool vsmcNotificationHandler(void *sensors, void *refCon, IOService *vsmc, IONotifier *notifier);
	float valueFor(int kind) {
		IOSimpleLockLock(lock);
		float v = kind == 1 ? psysW : kind == 2 ? voltV : kind == 3 ? gpuV : 0.0f;
		IOSimpleLockUnlock(lock);
		return v;
	}
};
OSDefineMetaClassAndStructors(SMCHPSensors, IOService)

#include "SMCHPFan.inc"

SMC_RESULT HpValue::readAccess() {
	OSIncrementAtomic(&gKeys[idx].reads);
	gLastReadAbs = mach_absolute_time();
	if (!gAlways && gKick && OSCompareAndSwap(0, 1, &gTimerRunning)) {
		OSIncrementAtomic(&gRestarts);
		thread_call_enter(gKick);   // never block or take the work loop gate in the SMC read path
	}
	float v = gSelf ? gSelf->valueFor(gKeys[idx].kind) : 0.0f;
	*reinterpret_cast<uint32_t *>(data) = VirtualSMCAPI::encodeFlt(v);
	return SmcSuccess;
}

void SMCHPSensors::tick() {
	uint64_t e = 0, ps = 0;
	const bool eok = psysOk && rdmsr64c(0x64D, &e);
	// MSR 0x198 is per core: read it with interrupts off so cpu_number() names the CPU the value came from
	boolean_t ie = ml_set_interrupts_enabled(false);
	const int cpu = cpu_number();
	const bool vok = voltOk && rdmsr64c(0x198, &ps);
	ml_set_interrupts_enabled(ie);
	int vgt = 0; size_t vl = sizeof vgt;
	const bool gok = sysctlbyname("debug.xegfxaccel_gpu_vgt_mv", &vgt, &vl, nullptr, 0) == 0;
	const uint64_t now = mach_absolute_time();
	IOSimpleLockLock(lock);
	ticks++;
	gpuSrc = !gok ? -1 : (vgt > 0 ? 1 : 0);
	gpuV = (gok && vgt >= 300 && vgt <= 1500) ? vgt / 1000.0f : 0.0f;
	if (psysOk) {
		if (!eok) psysErr++;
		else {
			uint64_t dtNs = 0; absolutetime_to_nanoseconds(now - psysT0, &dtNs);
			const uint32_t cur = (uint32_t)e, d = cur - psysLast;
			if (dtNs >= 200000000ULL) {
				const double joules = (double)d / (double)(1ULL << energyUnitBits);
				const double w = joules * 1e9 / (double)dtNs;
				psysW = (w >= 0 && w < 500) ? (float)w : psysW;
				psysLast = cur; psysT0 = now;
			}
		}
	}
	if (voltOk) {
		if (!vok) voltErr++;
		else {
			const uint32_t raw = (uint32_t)((ps >> 32) & 0xFFFF);
			const float v = raw / 8192.0f;
			voltRawLast = ps; voltCpuLast = cpu;
			if (cpu >= 0 && cpu < 64) { cpuSeenMask |= 1ULL << cpu; cpuMv[cpu] = (uint16_t)(v * 1000); }
			if (raw) {
				voltNonZero++; if (cpu >= 0 && cpu < 64) cpuNonZeroMask |= 1ULL << cpu;
				if (v > voltMaxSeen) voltMaxSeen = v;
				if (v > voltRecent[0]) voltRecent[0] = v;
			} else voltZero++;
			voltV = voltRecent[0] > voltRecent[1] ? voltRecent[0] : voltRecent[1];
			if ((ticks & 1) == 0) { voltRecent[1] = voltRecent[0]; voltRecent[0] = 0; }
		}
	}
	IOSimpleLockUnlock(lock);
	if (!gAlways) {
		const uint64_t last = gLastReadAbs;   // may be newer than now (read during this tick)
		uint64_t idleNs = 0;
		if (now > last) absolutetime_to_nanoseconds(now - last, &idleNs);
		if (idleNs > kIdleStopMs * 1000000ULL) {
			// no reader: stop. A read that raced with this check restarts the timer (it sees 0 after this store).
			OSIncrementAtomic(&gIdleStops);
			OSCompareAndSwap(1, 0, &gTimerRunning);
			return;
		}
	}
	timer->setTimeoutMS(1000);
}

static int smchpsStatus SYSCTL_HANDLER_ARGS {
	char b[2048];
	int n = 0;
	auto s = gSelf;
	if (!s) { n = snprintf(b, sizeof b, "SMCHPSensors not running"); return SYSCTL_OUT(req, b, n + 1); }
	IOSimpleLockLock(s->lock);
	const bool po = s->psysOk, vo = s->voltOk, pr = s->probe;
	const float pw = s->psysW, vv = s->voltV, vm = s->voltMaxSeen;
	const uint32_t pe = s->psysErr, ve = s->voltErr, vz = s->voltZero, vn = s->voltNonZero, t = s->ticks;
	const uint64_t raw = s->voltRawLast, seen = s->cpuSeenMask, nz = s->cpuNonZeroMask; const int vc = s->voltCpuLast;
	uint16_t mv[64]; memcpy(mv, s->cpuMv, sizeof mv);
	const float gv = s->gpuV; const int gs = s->gpuSrc;
	IOSimpleLockUnlock(s->lock);
	n = snprintf(b, sizeof b, "SMCHPSensors %s ticks %u | PSYS %s %d mW (err %u) | VCAC %s %d mV, max seen %d mV, samples "
	             "zero %u nonzero %u (err %u), last cpu %d raw 0x%016llx, cpus seen 0x%llx nonzero 0x%llx | probe %d",
	             xStringify(MODULE_VERSION), t, po ? "on" : "off", (int)(pw * 1000), pe, vo ? "on" : "off", (int)(vv * 1000),
	             (int)(vm * 1000), vz, vn, ve, vc, raw, seen, nz, pr ? 1 : 0);
	n += snprintf(b + n, sizeof b - n, " | timer %s running %d restarts %d idle-stops %d", gAlways ? "always" : "on-demand",
	              (int)gTimerRunning, (int)gRestarts, (int)gIdleStops);
	n += snprintf(b + n, sizeof b - n, " | VG0C %d mV (accel sysctl %s) | per-cpu mV:", (int)(gv * 1000),
	              gs < 0 ? "absent" : gs ? "value" : "0");
	for (int c = 0; c < 64 && n < (int)sizeof b - 300; c++)
		if (seen & (1ULL << c)) n += snprintf(b + n, sizeof b - n, " %d=%u", c, mv[c]);
	n += snprintf(b + n, sizeof b - n, " | reads:");
	for (size_t i = 0; i < kKeyCount && n < (int)sizeof b - 16; i++) {
		if (gKeys[i].kind == 0 && !pr) continue;
		n += snprintf(b + n, sizeof b - n, " %s=%d", gKeys[i].name, (int)gKeys[i].reads);
	}
	return SYSCTL_OUT(req, b, strlen(b) + 1);
}
SYSCTL_PROC(_debug, OID_AUTO, smchps_status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, smchpsStatus, "A",
            "SMCHPSensors: sources, values and per-key read counts");

bool SMCHPSensors::start(IOService *provider) {
	if (!IOService::start(provider)) return false;
	int dummy = 0;
	if (PE_parse_boot_argn("-smchpoff", &dummy, sizeof dummy)) { IOLog("SMCHPSensors: off (-smchpoff)\n"); return false; }
	probe = PE_parse_boot_argn("-smchpprobe", &dummy, sizeof dummy);
	gAlways = PE_parse_boot_argn("-smchpalways", &dummy, sizeof dummy);
	setProperty("VersionInfo", xStringify(MODULE_VERSION));
	lock = IOSimpleLockAlloc();
	if (!lock) return false;
	uint64_t unit = 0, e1 = 0, e2 = 0, ps = 0;
	if (rdmsr64c(0x606, &unit) && rdmsr64c(0x64D, &e1)) {
		energyUnitBits = (uint32_t)(unit >> 8) & 0x1F;
		IOSleep(50);
		if (rdmsr64c(0x64D, &e2) && (uint32_t)e2 != (uint32_t)e1 && energyUnitBits) {
			psysOk = true; psysLast = (uint32_t)e2; psysT0 = mach_absolute_time();
		}
	}
	if (rdmsr64c(0x198, &ps)) voltOk = true;
	IOLog("SMCHPSensors %s: PSYS (MSR 0x64D) %s [0x%llx -> 0x%llx, unit 2^-%u J]; VCAC (MSR 0x198 47:32) %s [raw 0x%llx on cpu %d]; probe %d\n",
	      xStringify(MODULE_VERSION), psysOk ? "on" : "off", e1, e2, energyUnitBits, voltOk ? "on" : "off", ps, cpu_number(), probe);
	for (size_t i = 0; i < kKeyCount; i++) {
		const int k = gKeys[i].kind;
		if ((k == 1 && !psysOk) || (k == 2 && !voltOk) || (k == 0 && !probe)) continue;
		VirtualSMCAPI::addKey(gKeys[i].key, vsmcPlugin.data, VirtualSMCAPI::valueWithFlt(0, new HpValue(i)));
	}
	gFan = SMCHPFan::create(this);
	if (gFan && !PE_parse_boot_argn("-smchpfannosmc", &dummy, sizeof dummy)) gFan->addSmcKeys(vsmcPlugin.data);
	if (vsmcPlugin.data.size() == 0) { IOLog("SMCHPSensors: no real source and no probe: not registering\n"); return false; }
	qsort(const_cast<VirtualSMCKeyValue *>(vsmcPlugin.data.data()), vsmcPlugin.data.size(), sizeof(VirtualSMCKeyValue), VirtualSMCKeyValue::compare);
	workloop = IOWorkLoop::workLoop();
	timer = IOTimerEventSource::timerEventSource(this, [](OSObject *o, IOTimerEventSource *) {
		if (auto s = OSDynamicCast(SMCHPSensors, o)) s->tick();
	});
	if (!workloop || !timer || workloop->addEventSource(timer) != kIOReturnSuccess) return false;
	gKick = thread_call_allocate([](thread_call_param_t, thread_call_param_t) {
		if (gSelf && gSelf->timer) gSelf->timer->setTimeoutMS(1);   // sample now, then every second while read
	}, nullptr);
	if (!gKick) gAlways = true;
	gSelf = this;
	sysctl_register_oid(&sysctl__debug_smchps_status);
	// first sample after 1 s as before (fills PSYS/VCAC); without readers the timer stops after kIdleStopMs
	gLastReadAbs = mach_absolute_time();
	gTimerRunning = 1;
	timer->setTimeoutMS(1000);
	sysctl_register_oid(&sysctl__debug_hpfan);
	sysctl_register_oid(&sysctl__debug_hpfan_status);
	sysctl_register_oid(&sysctl__debug_hpfan_mode);
	sysctl_register_oid(&sysctl__debug_hpfan_target);
	sysctl_register_oid(&sysctl__debug_hpfan_curve);
	vsmcNotifier = VirtualSMCAPI::registerHandler(vsmcNotificationHandler, this);
	return vsmcNotifier != nullptr;
}

void SMCHPSensors::stop(IOService *provider) {
	if (gFan) gFan->shutdown("stop");
}

bool SMCHPSensors::vsmcNotificationHandler(void *sensors, void *, IOService *vsmc, IONotifier *) {
	if (!sensors || !vsmc) return false;
	auto &plugin = static_cast<SMCHPSensors *>(sensors)->vsmcPlugin;
	return vsmc->callPlatformFunction(VirtualSMCAPI::SubmitPlugin, true, sensors, &plugin, nullptr, nullptr) == kIOReturnSuccess;
}

EXPORT extern "C" kern_return_t ADDPR(kern_start)(kmod_info_t *, void *) { return KERN_SUCCESS; }
EXPORT extern "C" kern_return_t ADDPR(kern_stop)(kmod_info_t *, void *) { return KERN_FAILURE; }
