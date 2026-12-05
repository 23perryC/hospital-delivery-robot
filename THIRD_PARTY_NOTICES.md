# Model Sources

We used premade hospital models along with our own walls,
furniture, signs, and room layout.

## Nurses’ Station

The nurses’ station came from the AWS RoboMaker Hospital World
models in this repository:

https://github.com/ZimaUSP/d_hospital_world

The model is in:
`models/aws_robomaker_hospital_nursesstation_01/`

We kept its original license and credit files in
`third_party/hospital_pack/`.

## Gazebo Fuel Models

We used these models from the OpenRobotics collection on
[Gazebo Fuel](https://app.gazebosim.org/fuel/models):

- IVStand — IV poles
- InstrumentCart1 — medical carts
- MetalCabinet — storage cabinets
- PatientWheelChair — wheelchairs with patients
- Scrubs — nurses
- TrolleyBed — empty stretchers
- TrolleyBedPatient — stretchers with patients

The setup script downloads these models. Their links are listed
in `config/fuel_assets.json`. Each model keeps its own license
and credits.

## Hospital Layout

We based the floor plan on an emergency department reference
image and changed it to fit our simulation.
