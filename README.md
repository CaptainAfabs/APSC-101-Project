# Automated Hydroponic Nutrient Dosing System

A first year engineering design project: a six person team designed, modelled and 3D printed an automated hydroponic system that keeps a reservoir in range for pH and nutrient concentration without human intervention. This repository shows my part of the work, the single nutrient dispenser, the peristaltic pump holder and the integrated master assembly.

![The built prototype dosing a reservoir](media/prototype_photo.jpg)

![Master assembly](renders/iso_MasterAssembly.png)

## Working prototype

[![Prototype demo](media/prototype_demo.gif)](media/prototype_demo.mp4)

Click the animation for the full one minute demo ([`media/prototype_demo.mp4`](media/prototype_demo.mp4)). It shows the built system running a dosing cycle: the OLED reports cycle state, TDS and pH against their target bands, the spindexer releases a resin capsule into the reservoir, the stir bar mixes it in, and the peristaltic pump and mixing jar work alongside the acrylic frame.

## What the system does

An Arduino Mega reads a pH probe, a TDS probe and a non contact liquid level sensor. When a reading is out of range, the system doses only what is needed.

- **Nutrient dosing:** a single servo dispenser releases nutrient resin capsules one at a time through a rotating spindexer.
- **pH adjustment:** a peristaltic pump meters pH solution through tube clips.
- **Mixing:** a submersible pump and stir bar mix the reservoir, and a diaphragm pump moves liquid.
- **Interface and safety:** an OLED display shows status, and an emergency stop is built into its stand.

Everything mounts on a perforated acrylic base with two vertical acrylic panels and a raised shelf. Every printed part is PLA (1.24 g/cm3) and follows the pegboard hole pattern, so any part can be moved or replaced without redesigning the others.

## My contribution

| Part | Drawing | Overall size (mm) | Mass (g) | Mass reduction |
|---|---|---|---|---|
| Dispenser base | DWG 141-01 | 103.8 x 35.0 x 18.0 | 12.6 | Removed as much of the circle as possible so only a half circle remains, and added fillets to thin the walls |
| Dispenser top | DWG 141-02 | 28.3 x 29.5 x 51.0 | 6.4 | Hollowed out the side behind the wall |
| Peristaltic pump holder | DWG 141-03 | 5.4 x 55.0 x 33.0 | 3.5 | Added cuts and holes wherever material is not needed to hold the pump |
| Spindexer | DWG 141-04 | 26.0 x 26.0 x 40.4 | 7.4 | Hollowed out the center spline |

I also integrated all of the team's printed parts into one master assembly, prepared the part files for printing, checked the print volume in the slicer, and produced the exploded views and working drawings.

![Dispenser base](renders/iso_DispenserBase.png)
![Spindexer](renders/iso_Spindexer.png)

## Engineering decisions

- **Concept selection:** I compared a linear dispenser, the spindexer and a pump filled option in a decision matrix. The spindexer scored 15 against 14 for each alternative, so I modelled that one.
- **Modeling drove the geometry:** a spreadsheet model sized the dispenser hole to raise nutrient concentration by about 390 ppm in two doses, and an error budget showed that calibration, not equation detail, was the main source of uncertainty. A Monte Carlo run tested the target against that uncertainty.
- **Draft angle from the model:** clumped nutrient could jam the bore, so the spindexer bore tapers from 3.95 to 4.85 mm over 10 mm, about 2.6 degrees per side.
- **Simulation checks:** static stress, buckling and harmonic studies on the dispenser in Fusion 360 found no issues.
- **Print budget:** the full printed set came to 48,477 mm3 in the slicer, under the 60,000 mm3 limit set for the project.

## Drawings

Working drawings with dimensions, tolerances, notes and title blocks, plus exploded views with balloons. Personal names were removed from the title blocks.

| | |
|---|---|
| [Master assembly, exploded view (A0)](drawings/141-master-exploded-view.png) | [Dispenser assembly, exploded view](drawings/141-05-dispenser-exploded-view.png) |
| [Dispenser base, DWG 141-01](drawings/141-01-dispenser-base.png) | [Dispenser top, DWG 141-02](drawings/141-02-dispenser-top.png) |
| [Pump holder, DWG 141-03](drawings/141-03-peristaltic-pump-holder.png) | [Spindexer, DWG 141-04](drawings/141-04-spindexer.png) |

## Fusion 360 assembly

[`cad/141_Hydroponic_Dosing_Assembly.f3z`](cad/141_Hydroponic_Dosing_Assembly.f3z) is the full Fusion 360 assembly of the dosing system, with the dispenser, pumps, sensors, electronics, gear box and frame. Download it and open it in Fusion 360 with File, Open, Open from my computer. Personal details and component names tied to people have been removed.

## 3D print files

Ready to slice 3MF files for the four printed parts of the dispenser, in PLA. Open them in PrusaSlicer, Bambu Studio or Fusion 360.

- [`cad/print_files/141_DispenserBase.3mf`](cad/print_files/141_DispenserBase.3mf)
- [`cad/print_files/141_DispenserTop.3mf`](cad/print_files/141_DispenserTop.3mf)
- [`cad/print_files/141_PeristalticPumpHolder.3mf`](cad/print_files/141_PeristalticPumpHolder.3mf)
- [`cad/print_files/141_Spindexer.3mf`](cad/print_files/141_Spindexer.3mf)

The slicer profile used for the prints (Prusa MK3S, 0.4 mm nozzle, PLA) is [`print_settings/MK3_PLA_profile.ini`](print_settings/MK3_PLA_profile.ini).

## Components

Printed parts (PLA) are in `cad/print_files/`. The assembly also uses these purchased and library components:

| Group | Components |
|---|---|
| Controller and electronics | Arduino Mega 2560, Adafruit Motor Shield V2, breadboard, 0.96 inch OLED, start and emergency stop buttons |
| Actuators | SG90 micro servo, DC motor, diaphragm pump, peristaltic pump, submersible centrifugal pump |
| Sensors | pH probe, TDS probe, non contact liquid level sensor |
| Structure | Perforated acrylic base, vertical panels and shelves, L brackets, 4 40 standoffs, bushing and dowel shaft |
| Mixing | Spur gears (10 and 30 teeth), worm gear, gear box, stir bar, magnet holder |
| Hardware | M2.5, M3 and M4 socket head cap screws, M3 hex nuts |
| Containers | Reservoir containers and funnel |

## Electronics and firmware

- [`electronics/wiring_diagram.png`](electronics/wiring_diagram.png): wiring diagram built in Fritzing with 11 components and two power supplies: Arduino Mega with a motor shield, servo, OLED, start and emergency stop buttons, DC motor and submersible pump, diaphragm and peristaltic pumps, TDS and pH probes and a water level sensor.
- [`firmware/hydro_doser.ino`](firmware/hydro_doser.ino): Arduino sketch that runs the dosing cycle. It reads TDS and pH with two point calibration saved in EEPROM, doses with the servo or the peristaltic pump only when a reading is out of band, stops every actuator on an emergency stop, enforces a level sensor overflow limit, logs the rise per dose against the 390 ppm target and shows status on the OLED.

## Dosing model

[`model/Hydroponic_Doser_Master_Model.xlsx`](model/Hydroponic_Doser_Master_Model.xlsx) is the 12 sheet workbook behind the dispenser sizing: inputs, calibration, hole sizing solver, mechanics, a comparison of ten candidate holes, a thickness sweep, an error budget, a Monte Carlo run, pH and pump correction, control loop timing and method notes.

## Full design report

[`report/Design_Report_redacted.pdf`](report/Design_Report_redacted.pdf) is the complete 31 page report: overall description, a description of every printed part with size, quantity, mass and drawing number, the mass table (92.8 g total for all designed parts), the master and dispenser exploded views, and 19 working drawings. Names and student numbers were removed, so some owner fields are blank. Pages are images, so the text is not searchable.

## What I learned and what I would change

- **Test earlier with real numbers.** The dosing model and the part masses started from estimated inputs. Building the prototype and running real dosing cycles showed how much the model depends on calibration, so next time I would measure the dose per capsule and the probe response before sizing anything.
- **Iterate on the small features.** The spindexer and dispenser holes needed several size variations to get one capsule to drop reliably without jamming, which is why the dosing model compares ten candidate hole sizes and sweeps wall thickness. I would print a hole size test strip on day one.
- **Design for removal of material, not just fit.** The mass reduction work on the base, top, pump holder and spindexer saved weight and print time without changing the functional features. I would set a mass budget per part at the start instead of trimming at the end.
- **Keep the control logic simple and safe.** The firmware only doses when a reading is out of band, stops every actuator on an emergency stop and enforces a level limit. With more time I would add a logged history of pH and TDS so the control loop could be tuned from data.
- **Document as you go.** Keeping the drawings, the model and the code in step with the CAD took the most coordination on a six person team, so a shared naming scheme and a single assembly file would have saved time.

## Tools

Fusion 360 (modeling, assemblies, drawings, simulation), Excel (dosing model, error budget, Monte Carlo), Fritzing (wiring), Arduino C++ (firmware), PrusaSlicer, 3D printing in PLA.

## Notes

Masses are calculated from the CAD models assuming solid PLA, not measured from prints. The dosing model still ran on estimated inputs, with calibration tests planned to replace them. This is a course project, shared as a portfolio piece.

## License

MIT, see [`LICENSE`](LICENSE).
