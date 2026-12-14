# Changelog

## 1.0.0 - 2026-12-14
- One Mega and one Uno sketch per stage, with all user settings in a block at the top.
  Stage 1 is built from `chamber_50c` + `mos_uno`; Stage 2 from `chamber_vsweep_r5` + `mos_vsweep`.
- Stage 1 Mega: `START_COND` added; default condition list 25-45 °C x 50-80 %RH.
- Stage 1 Uno: `time_sec` is `unsigned long` (no wrap after about 9 h).
- `run_logger.py` replaces `chamber_logger.py`, `merge_run.py` and `vsweep_sequencer.py`.
  Checked against session M1: identical `merged.csv` (231,393 rows) and the same 12 heater sweeps.
