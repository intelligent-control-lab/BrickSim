export module bricksim.core.units;

namespace bricksim {

export using BrickUnit = int;
export constexpr double BrickUnitLength = 0.008; // 8 mm per stud

export using PlateUnit = int;
export constexpr double PlateUnitHeight = 0.0032;   // 3.2 mm per plate
export constexpr BrickUnit BrickHeightPerPlate = 3; // 1 brick height = 3 plates

export constexpr double StudDiameter = 0.0048; // 4.8 mm stud diameter
export constexpr double StudHeight = 0.0017;   // 1.7 mm stud height

} // namespace bricksim
