# DC-3 inputs for the mission preview

Small generated inputs the preview needs, kept here (not in the ignored `runs/`) so a fresh clone can build the page.
Every value is an UNRESOLVED placeholder of a hypothetical vehicle.

| File | What | Made by |
| --- | --- | --- |
| `margin_481.267.csv` | DC-3's margin plan igniting at 481.3 s, the booster return that reaches the S-08 gate | `python -m vtvl.dc3_margin_study` (`docs/reports/DC3_GLIDE_PREDICTOR_STUDY.md`, section 5b) |
| `margin_study.json` | That study's results; the preview test checks the flight against it | the same |
| `rbc/R2200_S500_run1/` | The RB-c booster design (vehicle and separation state) the plan belongs to | the RA/RB-c studies (`resize_restage`, `rb_guided_study`) |
