; Craft-owned AGC-style 16-bit GNC program for _test_probe
; Loaded dynamically from crafts/_test_probe/fsw/probe_gnc.asm
; Registers: R0 = situation index (0=ORBIT, 1=BRAKE, 2=ALERT, 3=DESCENT, 4=SURFACE)
;            R1 = HAT (m), R2 = |Vz| (m/s), R3 = throttle %
START:
    LOAD R0, 0
    LOAD R3, 0
    HALT
