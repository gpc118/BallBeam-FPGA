# Testing and Results

## Verification done

| Check | Tool | Result |
|---|---|---|
| Parse and elaborate | pyslang | No errors |
| Elaborate, driver conflicts | Yosys `check -assert` | No errors, no multiple drivers |
| Synthesis / implementation | Vivado | _TODO: utilization (LUT / FF / DSP)_ |
| Timing at 100 MHz | Vivado timing summary | _TODO: WNS = ___ ns_ |

## Hardware test plan

Fill in the **Result** column with what was measured on the rig.

| # | Test | Pass criterion | Result |
|---|---|---|---|
| 1 | Vivado timing summary | WNS ≥ 0 at 100 MHz | _TODO_ |
| 2 | Ball held at the far end | Display shows ~22.0, no **E** | _TODO_ |
| 3 | Manual → auto switch | No beam jump | _TODO_ |
| 4 | Release from the far end | Ball leaves the end within 1 s | _TODO_ |
| 5 | Settling at the set point | Within ±0.3 in, no sustained oscillation | _TODO_ |
| 6 | Sensor blocked by hand | **E** shown, beam returns to level | _TODO_ |
| 7 | Push disturbance | Ball returns to the set point | _TODO_ |

## Observations

> _TODO: add bench notes, settling times, photos or scope captures (save them in `docs/media/`)._
