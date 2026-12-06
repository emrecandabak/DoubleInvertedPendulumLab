# DLS-LAB — Student lab guide for the web laboratory

`DLS-LAB_lab_guide.pdf` is the guide students follow. It is 22 pages and was written for the web lab on `master`. It covers:

- how to start the API and the web page;
- a numbered tour of the screen;
- four experiments, each with a goal, theory, setup, expected values and a box to record results:
  1. open loop, plant models and solvers;
  2. LQR: a push, a reference step, and the weight R;
  3. cascade PID, integral action, and Auto-Calculate;
  4. swing-up with the supervisor;
- saving and handing in, troubleshooting, and reference tables.

## Rebuilding the PDF

Run this here twice:

```powershell
pdflatex DLS-LAB_lab_guide.tex
```

It needs a TeX distribution with `tcolorbox`, `tikz`, `siunitx` and `listings`. Images are read from `img/`.

## Where the numbers come from

Every expected value in the guide comes from `tools/LabGuideCheck`. That program runs `LabEngine` (RK4, dt = 1 ms) with the same settings the guide asks students to use:

```powershell
dotnet run --project tools/LabGuideCheck -c Release
```

If the controllers or the defaults change, run it again and update the expect boxes.

## Screenshots

The images in `img/` come from the running web lab:

1. Start the API and Vite.
2. Take the raw screenshots with headless Edge:

   ```powershell
   node tools/shoot_lab.mjs <absolute path>/shots/lab
   ```

   Also run `shoot_help.mjs` and `shoot_err.mjs`. Stop the API before running `shoot_err.mjs`, because it captures the "no server" banner.
3. Run `python prep_img.py` inside `tools/`. It crops the screenshots and adds the numbered orange callouts.
