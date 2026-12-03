# Magnetic field stage for a millimeter-scale soft robot

ME 491/696 Final Project (Topic 1), University of Hawaiʻi at Mānoa, Fall 2026
Team: Winry Xiaoyi Cigna and Reagan ____

A 3-servo stage that slides, steers and spins a 19.05 mm N52 magnet under a printed sheet, so the field bends and rolls a magnetic soft robot. Also included: a 3D simulator with a baseline model and a refined model.

**Website:** open `index.html`, or see the GitHub Pages link once it's on.

## Turn on the website (GitHub Pages)
1. Upload everything in this folder to the root of the repo, keeping the folders as they are.
2. In the repo, go to **Settings → Pages**.
3. Under **Source**, choose **Deploy from a branch**. Pick `main` and `/ (root)`, then **Save**.
4. After about a minute the site is live at `https://<username>.github.io/<repo-name>/`.

## What's in here
| Path | Contents |
|---|---|
| `index.html` | The project website (all 5 required sections) |
| `simulator.html` | Interactive simulator (single file; the 3D view loads three.js from cdnjs) |
| `cad/v2/` | V2 STL parts, current version as built (mm) |
| `cad/assembly/` | V2 parts placed in position, plus reference servo, horn and magnet models |
| `cad/concept/` | Early concept CAD (not printed) |
| `cad/*.zip` | The same three sets, zipped |
| `cad/source/` | Python scripts that generate the STLs |
| `code/magnet_stage/magnet_stage.ino` | Arduino Uno control program |
| `code/sim_core.js` | Simulator physics core |
| `assets/` | Stylesheet, photos, CAD renders and diagrams |

## Still to fill in (search `index.html` for `tag`, `pending` or `—`)
- Reagan's last name
- Team contributions table
- Robot sample source (provided or made by us)
- Experiment videos and data (Section 4) and the comparison table (Section 5)
- AI reflection: rewrite the draft in your own words

Adding a video: put the `.mp4` in `assets/video/` (keep it under about 25 MB) and add
`<video src="assets/video/NAME.mp4" controls width="100%"></video>` in Section 4.
