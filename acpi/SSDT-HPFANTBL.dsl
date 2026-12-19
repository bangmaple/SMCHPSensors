/*
 * SSDT-HPFANTBL: select the HP EC fan table (EC0.AFAN, EC RAM 0x2D) from macOS, for SMCHPSensors 1.2.0 modes 7/8.
 * On Windows, Intel DTT writes AFAN through \_SB.IETM.IMOK -> PNVN/PNVO (ssdt20): AFAN = FANS (3 bits).
 * HP's DTT data vault (ssdt20 GDDV, APAT "NotifyPlatform") uses only FANS=0 (every normal policy) and
 * FANS=1 ("H28_UMA_AC_Performance" and "H28_UMA_Safety mode"), so only 0 and 1 are accepted here.
 * The EC keeps its own closed-loop curve and all of its protections; AFAN only picks which curve.
 * XFTB(Arg0): Arg0 0 or 1 = write AFAN = Arg0 (as PNVN does, whole byte), anything else = read only.
 * Returns AFAN after the access, or 0x100 if not Darwin / EC region not ready (ECRG 0).
 */
DefinitionBlock ("", "SSDT", 2, "HPPB", "HPFANTBL", 0x00000000)
{
    External (_SB_.WMIV, DeviceObj)
    External (_SB_.PC00.LPCB.EC0_.ECRG, IntObj)
    External (_SB_.PC00.LPCB.EC0_.ECMX, MutexObj)
    External (_SB_.PC00.LPCB.EC0_.AFAN, FieldUnitObj)

    Scope (_SB.WMIV)
    {
        Method (XFTB, 1, Serialized)
        {
            Local0 = 0x0100
            If (_OSI ("Darwin"))
            {
                If (\_SB.PC00.LPCB.EC0.ECRG)
                {
                    Acquire (\_SB.PC00.LPCB.EC0.ECMX, 0xFFFF)
                    If ((Arg0 <= One))
                    {
                        \_SB.PC00.LPCB.EC0.AFAN = Arg0
                    }

                    Local0 = \_SB.PC00.LPCB.EC0.AFAN
                    Release (\_SB.PC00.LPCB.EC0.ECMX)
                }
            }

            Return (Local0)
        }
    }
}
