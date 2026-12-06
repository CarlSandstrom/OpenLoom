---
description: Run a OpenLoom example
---

Run a OpenLoom example executable.

The examples are listed in the Examples section of `CLAUDE.md` (kept in sync with `src/Examples/` by `./scripts/check-docs.sh`). Each `.cc` under `src/Examples/` builds to the same path under `build/`:

- `build/src/Examples/2D/<name>`
- `build/src/Examples/3D/Surface/<name>`
- `build/src/Examples/3D/Volume/<name>`

If $ARGUMENTS is provided, find the executable (`find build/src/Examples -type f -executable -name "<name>"`) and run it. The STEP examples (`MeshStepFile2D`, `MeshStepFile3DSurface`, `MeshStepFile3DVolume`) take `<step-file> [--composite <id>=<face>,...]...`; real parts live in `src/Examples/3D/STEP/`.

If no argument provided, list available examples and ask which one to run.

After running, mention that output can be viewed with: `paraview <output>.vtu`
