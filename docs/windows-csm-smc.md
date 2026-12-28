# J516c legacy CSM power service

This is an experimental option for a dedicated J516c legacy boot. Leave it off for normal Windows boots. It needs exclusive access to the SMC mailbox. Never run it with an OS driver that owns the same endpoint.

- The normal build omits the service.
- Build with `WINDOWS=1 RELEASE=1 CSM_SMC=1` for read-only sampling.
- Adding `CSM_BOOST=1` permits a loud, maximum-speed cooling test. A firmware hang can leave the fans in manual mode until reboot. Keep this option off for unattended use.

Only the boot CPU on T6031 board 0x46 advertises capability bit 4. After CSM preparation, operation 4 samples the fixed sensor list at most once a second. Operation 5 closes the session. No guest memory, key name or fan target is accepted. A command transport failure suppresses further samples until close. A missing key clears only the affected validity bit.

## Register layout

Each result starts with the standard CSM acknowledgement in x0. A zero mask means no valid data. A normal caller polls every two seconds.

| Register | Bits | Value |
| --- | --- | --- |
| x1 | 0–9 | Validity bits in field order, from charge percent through fan 1 maximum |
| x1 | 16–47 | Four bytes for battery percent, AC present, SMC charging flag and cooling policy |
| x2 | 0–31 | Two signed 16-bit temperatures in tenths of a degree Celsius, hottest sampled SoC sensor then battery |
| x2 | 32–63 | Two 16-bit fan tachometers in RPM |
| x3 | 0–31 | Two 16-bit maximum speeds in RPM |
| x3 | 32–47 | SMC discharge estimate in minutes, zero if unavailable |

The charging flag describes the controller state. Low-power adapters may not cover total system draw. Policy 1 means both modes read automatic or system. Policy 2 requires both manual modes, matching maximum targets and both tachometers at or above 80% of their maxima. During transitions the policy can be unavailable.

## Cooling test

The optional boost starts at a sampled 75 °C. It checks both key layouts, existing modes and hardware limits. Only the unmodified maximum from each fan is written as its target. A pre-existing manual override is left alone. The mode change can take several polls. The target and tachometers must agree within 16 seconds. An unsuccessful transition disarms the test for the session and attempts to release any controls it acquired.

On a sustained J516c test the SMC reclaimed both fans and reported system mode (3/3). Stop boosting for that session without sending further mode writes. System mode describes ownership only. Check the measured RPM and temperature independently. Both tachometers reached zero in this test while the CSM workload guard remained available.

After 20 seconds at or below 65 °C, or on normal close, release the acquired fans and relock test mode if this session opened it. Confirmation waits up to 500 ms for both modes to read automatic or system. A release warning requires an operator check. This experiment does not provide a hardware thermal cutoff or independent watchdog.

For a supervised check, record the exact firmware revisions, automatic RPM, target limits, highest temperature and both tachometers during the ramp. Close the session and confirm the release message before handing the controller to another OS. Preserve only filtered numeric observations in public reports.
