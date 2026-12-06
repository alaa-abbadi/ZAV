# ZAV preliminary mass and balance budget

Planning estimates, not slicer outputs. PETG density assumed 1.27 g/cm³, 20% core infill, 2.4 mm perimeter budget and about 0.8 mm top/bottom skins; thin sections are near solid. Purchased parts use separate mass assumptions. No payload, screws, straps, wiring, regulators or manufacturing variation included.

| Stage | New PETG parts (g) | Installed additions used in budget (g) | Estimated upright folded CG relative to shaft axis height (mm) |
|---|---:|---:|---:|
| 1 Motor interface | 42 per printable fit model; not installed | 280 per real motor, provisional | 0 for motor CG assumption; not a robot |
| 2 Mounts | 32 each | 64 pair | −2, motor/bracket fit assembly |
| 3 Bottom deck and crash bars | 105 | 105 | −5 |
| 4 Wheels | 49 each | 98 + 12 TPU rings | −4 |
| 5 Middle deck | 70 | 70 + 50 electronics | +1 |
| 6 Top deck and bridge | 60 + 37 | 97 + 190 pack | +21 |
| 7 Shroud and standoffs | 170 + 1.5 each if mock-printed | 170 + 14 aluminum posts | +22 |
| 8 J1–J6 arm | 65 | 65 + 330 servos | ~+66 |
| 9 Gripper | 27 | 27 + 55 servo + ~1 elastomer pads | ~+77 |
| 10 Both poses | — | ~1,910 g total | ~+77 home; ~+66 forward |

CG is calculated as Σ(m × z)/Σm − 30 mm. Planning world Z moment arms: motors 30; mounts 15.3; bottom deck 3.7; wheels/rings 30; middle deck 61; electronics combined 71; top deck 105; bridge 131; battery 119.5; standoffs 82; shell 55.3; arm and gripper combined ~273 home / ~230 forward. Arm-only budget uses ~256 mm in the folded pose. Mass-weighted X is estimated about 4 mm forward of axle center at home and 22 mm forward at reach; these offsets are particularly sensitive to the hardware and arm configuration. Lateral trim is unverified. The all-solid CAD volume centroid is not the installed assembly CG. To trim the actual robot, measure masses and moments and adjust battery fore-aft position or add a deliberate trim provision before upright testing.
