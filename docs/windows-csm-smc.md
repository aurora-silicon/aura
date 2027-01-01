# J516c legacy CSM power service

This is an experimental option for a dedicated J516c legacy boot. Leave it off for normal Windows boots. It needs exclusive access to the SMC mailbox. Never run it with an OS driver that owns the same endpoint.

- The normal build omits the service.
- Build with `WINDOWS=1 RELEASE=1 CSM_SMC=1` for read-only sampling.
- Adding `CSM_BOOST=1` permits a loud, maximum-speed cooling test. A firmware hang can leave the fans in manual mode until reboot. Keep this option off for unattended use.

Only the boot CPU on systems with `/arm-io/smc` in the live ADT whose SMC reports battery charge (`BUIC <= 100`) and at least one fan (`FNum >= 1`) advertises capability bit 4 (1-fan laptops expose fan 0 telemetry only; optional boost remains gated to 2-fan machines). After CSM preparation, operation 4 samples the fixed sensor list at most once a second. Operation 5 closes the session. No guest memory, key name or fan target is accepted. A command transport failure suppresses further samples until close. A missing key clears only the affected validity bit.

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

The optional boost starts at a sampled 75 °C with spinning fans or 74 °C with two idle fans (or 69 °C / 68 °C when valid AC power is reported). It checks both key layouts, existing modes and hardware limits. Only the unmodified maximum from each fan is written as its target. A pre-existing manual override or active `Ftst` is left alone. The mode change can take several polls, including an asymmetric `3/0` or `0/3` readback while both fans switch from system to automatic mode. The target and tachometers must agree within 16 seconds. An unsuccessful transition disarms the test for the session and attempts to release any controls it acquired.

Before a fresh acquisition, require a readable, inactive one-byte `Ftst` even when both fans report automatic mode (0/0). Validate the fan count and tachometer widths before using a stopped sample. Check live modes before each control write, including on terminal close. During boost, reject a changed or invalid hardware maximum.

On a sustained J516c test the SMC reclaimed both fans and reported system mode (3/3). Stop boosting for that session without sending further control writes. If this session opened `Ftst`, continue read-only verification until it clears or the release deadline expires. Keep policy unknown while that check is pending or unconfirmed. System mode describes ownership only. Check the measured RPM and temperature independently. Both tachometers reached zero in this test while the CSM workload guard remained available.

After 20 seconds at or below 65 °C (or 59 °C on AC power, preserving the 9 °C hysteresis gap), or on normal close, release the acquired fans and relock test mode if this session opened it. Confirm both modes and any `Ftst` relock within six seconds without repeating writes. While the guest is live, sample on subsequent polls without waiting in the input loop; only terminal close waits for confirmation. Each poll or close checks live SMC state once before declaring an unconfirmed release. An unconfirmed release keeps policy unknown for the rest of the session and requires an operator check. This experiment does not provide a hardware thermal cutoff or independent watchdog.

For a supervised check, record the exact firmware revisions, automatic RPM, target limits, highest temperature and both tachometers during the ramp. Close the session and confirm the release message before handing the controller to another OS. Preserve only filtered numeric observations in public reports.

### J516c fan wake

At 74 °C the legacy workload guard already slows the guest when a rotor is
stopped. If two consecutive samples show two stopped fans in system mode
(3/3), verify zero targets, valid limits and inactive `Ftst`. Request `Ftst`
once. On this board the SMC then starts both fans. Do not write a manual
mode or target until automatic mode (0/0) and `Ftst` have been read back
and both tachometers have cleared 1,000 RPM on two consecutive polls.

Allow up to 10 seconds for the mode change and a separate 10 seconds for
both rotors to reach 1,000 RPM. If the first qualifying pair arrives near
the spin deadline, the very next poll may confirm it across that deadline
within two seconds of the first pair. A drop below 1,000 RPM on either fan
invalidates that pair. The original spin deadline never restarts.
Cancel a pending request below 70 °C (or 62 °C on AC power). A canceled wake
must also show a verified release. The 16-second target check begins only
after the writes. Keep policy unknown during the transition. Log the system
request, automatic readback and manual acquisition with their poll numbers,
temperatures and RPM. The host can match these to the G9SM sequence (two
per sample). Verify release by reading both modes and, when opened here,
the `Ftst` relock.

Never retry a rejected transition. A transport timeout ends transactions.
If either fan returns to system mode after both reached automatic mode
or during boost, leave that fan and the shared `Ftst` key alone for the
rest of the session. Release only a remaining fan that this session
acquired. Verify both modes and any outstanding relock before reporting
success. Never infer cooling from a command or the mode alone.

## Host replay

Run the offline sanitizer-backed state-machine replay against a modeled
J516c SMC without touching hardware:

```sh
python3 tools/windows_csm_smc_e2e.py --output /tmp/csm-smc-e2e
```
