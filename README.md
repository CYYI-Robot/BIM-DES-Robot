# BIM-DES-Robot

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25781066.svg)](https://doi.org/10.5281/zenodo.25781066)

Generates discrete event simulation models from IFC for construction robots. Robot activities come from the positions a robot can reach, not from building elements. This is the code for the paper "Reach-Based Simulation of Construction Robots from Building Information Models: Ceiling Drilling and Steel Bolting in Buildings".

## Install
Python 3.13 was used. `pip install -r requirements.txt`

## Building models
They are not included. Download them from their publishers.
- DigitalHub V2 (RWTH Aachen University, MIT license): https://github.com/RWTH-E3D/DigitalHub
- Medical-dental clinic (buildingSMART, CC BY 4.0): https://github.com/buildingsmart-community/Community-Sample-Test-Files
- West Riverside Hospital (W. Solihin, CC BY 3.0): https://openifcmodel.cs.auckland.ac.nz/ . Rename the IFC4 files to str.ifc, arc.ifc, mech.ifc, plumb.ifc and sprinkle.ifc.

The files `*.ifc` in `real/` hold only anchors derived from these models.

## Run
| Command | Result |
|---|---|
| `python demo.py` | Short check on the steel case |
| `python experiments.py` | Steel bolting experiments |
| `python drill.py` | Synthetic ceiling drilling layouts |
| `python real_bim.py <DigitalHub/Version_2>` | DigitalHub, services only |
| `python real_bundle.py <DigitalHub/Version_2>` | DigitalHub with ceiling hangers |
| `python gen_verify.py` | 4,400 comparison runs and error insertion |
| `python gen_real.py <DigitalHub/Version_2>` | Regeneration and comparison of activity definitions |
| `python second_building.py <clinic folder> <DigitalHub/Version_2>` | Second building and spacing limits |
| `python hospital.py <hospital folder>` | Third building (str, arc, mech, plumb, sprinkle .ifc of West Riverside Hospital; about 13 min) |
| `python plan_robustness.py <DigitalHub/Version_2> <clinic folder> <hospital folder>` | Splits of work and wrong estimates of the relocation time (Tables 15 and 16) |
| `python density_check.py <hospital folder>` | Density of anchors and saving (Table 14) |
| `python video_check.py` | Observed relocation times and replay test |

## Viewer
    python viewer.py digitalhub <DigitalHub/Version_2>     # about 5 min
    python -m http.server 8000 --directory viewer
Open http://localhost:8000/?m=digitalhub . Use the left and right arrow keys to step through the simulated run. `viewer/app.js` is built from `viewer/src.js` with esbuild and contains three.js (MIT license).

## Bolting times
Crew times for steel bolting follow Table 4 of Lim, Son and Lee (2011): 136, 929 and 306 min per tier for columns, girders and beams. Set the environment variable `STEEL_TIMES=table3` to use the task times in their Table 3 instead (1,046 min per tier). Version 1.0.0 used Table 3.

## Main files
`ifc_reader.py` reads work points, `feasibility.py` and `real_bim.py` find robot positions, `generator.py` builds, checks and runs the model, and `des.py` is the hand-coded reference model. Input values and their sources are in `data/inputs.csv`. Results are in `out/` and `real/`. Code comments are partly in Korean. `README_ko.md` lists known limitations in detail.

## License
MIT. See `THIRD_PARTY.md` for data and libraries from others.

## Limits
Savings are simulated and are not site forecasts. Arm kinematics, safety distances, travel paths and moves between floors are not modeled.
