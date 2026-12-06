# Tools

These are small console programs. They reference `src/DipLabSim.Simulation`, but they are not part of `DipLabSim.slnx`, so CI does not build them.

| Project | What it does |
|---|---|
| `TestHarness/` | Runs the integration tests and the numerical acceptance tests of the test report (DLS-TRP) against `DipLabSim.Simulation`. It prints one line per check and writes `results.json`. The recorded output is in `docs/test-results/`. |
| `LabGuideCheck/` | Prints the expected values used in the student lab guide (`docs/lab-guide`). |

```powershell
dotnet run --project tools/TestHarness -c Release
```

```powershell
dotnet run --project tools/LabGuideCheck -c Release
```
