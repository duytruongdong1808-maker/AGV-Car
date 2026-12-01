You are one of several Codex agents building a parametric Autodesk Fusion CAD assembly of the OhStem ORC K2 mecanum robot (base car only) as Python code run inside Fusion.
Working directory: D:\mecanum-autonomous-robot\fusion\HackerBu.

READ FIRST, completely: docs/CONTRACT.md, orc_k2/util.py, orc_k2/params.py, orc_k2/build.py, docs/reference_facts.md, docs/reference_layout.json (hardware research; images it cites are in refs/img/ — look at the relevant ones with your image viewer).

Rules that override everything:
- Edit ONLY the file(s) your role owns. Do not modify util.py, params.py, build.py, CONTRACT.md or other modules.
- You cannot run Fusion. Write careful, simple, deterministic code using util.py helpers (they are tested). Use only Fusion API calls you are sure of; prefer util helpers over raw API.
- Run `python -c "import ast,sys; ast.parse(open(sys.argv[1],encoding='utf-8').read())" <your file>` to syntax-check. You may also write a tiny host-side test with a fake `adsk` if useful, but do not commit fakes into orc_k2/.
- Recreate the REAL ORC K2 parts as described by the research (shape, relative layout), not a generic robot. Never present a guessed number as official: guesses are UNVERIFIED_ parameters with a comment saying what to measure.
- Keep the geometry simple enough to edit; separate bodies per physical part; meaningful body names.
- At the end, write a short report docs/module_<yourmodule>.md: what you built, which parameters you added (VERIFIED vs UNVERIFIED), assumptions, anchors/keepouts registered, and anything the integrator must check in Fusion.
