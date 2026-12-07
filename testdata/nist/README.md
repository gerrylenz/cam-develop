# NIST PMI test models (STEP AP242)

From the NIST MBE PMI Validation and Conformance Testing project,
"NIST PMI STEP Files" (https://www.nist.gov/document/nist-pmi-step-files).
NIST: the test cases, CAD models and STEP files can be used without
restrictions; acknowledgement appreciated. Files unchanged.

- `nist_ctc_04_asme1_ap242-e1.stp` — CTC 4: callout `4X M12x1.75-6H` on
  cosmetic thread cylinders (holes modelled at the core Ø10.2), plus 12
  thread cylinders r 4 without callout text.
- `nist_stc_10_asme1_ap242-e2.stp` — STC 10: callouts `2X M3 x 0.5-6g` on
  hole faces modelled at the nominal Ø3.

Used by the thread-from-STEP tests (`src/cad/step_threads.rs`).
