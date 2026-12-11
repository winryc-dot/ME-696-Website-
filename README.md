# Magnetic field stage for a millimeter-scale soft robot

ME 491/696 Final Project (Topic 1), University of Hawaiʻi at Mānoa, Fall 2026
Team: Winry Xiaoyi Cigna and Reagan Chinen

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
| `simulator.html` | Interactive simulator. The 3D view loads three.js from cdnjs, and its "Whole setup (CAD)" view loads the STLs in `cad/assembly/` |
| `cad/v2/` | V2 STL parts, current version as built (mm) |
| `cad/assembly/` | V2 parts placed in position, plus reference servo, horn and magnet models |
| `cad/concept/` | Early concept CAD (not printed) |
| `cad/*.zip` | The same three sets, zipped |
| `cad/source/` | Python scripts that generate the STLs |
| `code/magnet_stage/magnet_stage.ino` | Arduino Uno control program |
| `code/sim_core.js` | Simulator physics core |
| `code/tracking/` | Robot tracking and sensor-reading scripts (Python, OpenCV); see `config.py` |
| `data/` | Tracked robot position at five heights (45–61 mm) and measured magnetic field at four of them (CSV) |
| `assets/video/` | Experiment recordings: tracked robot (in front of a cm ruler) and sensor readout for each height, plus the steering test |
| `assets/` | Stylesheet, photos, CAD renders and diagrams |

## Still to add
- Sensor recording for Height 3 (53 mm): the Trial 3 file we have is a copy of Trial 1
