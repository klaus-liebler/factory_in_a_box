// FU-20 Lehrumrichter in der FCU (docs/fu20.md): ein Frequenzumrichter-Modell mit dem Registerabbild
// eines realen Kompaktumrichters (Block 300..399, schema/register_map/VfdConveyor*.cs). Ist VfdConveyorEnable = 1,
// stellt er das Förderband (ConveyorPwm) aus seiner Drehzahl: Rampen, Grenzen, Störungen und das
// Bedienfeld wirken so am echten Band, obwohl es nur über einen MOSFET läuft.
// Ein zweites Gerät gleicher Art stellt den Kompressor (CompressorPwm, VfdCompressorEnable, Holding ab 200,
// Input ab 270); setup(), cycle() und store_pending_changes() bedienen beide.
#pragma once

#include <cstdint>

namespace fcu::fu20 {

/// Parameter aus dem Flash laden (I/O-Thread, vor dem ersten cycle(); settings::mount() ist gelaufen).
void setup() noexcept;
/// Ein I/O-Zyklus: Registerabbild lesen, Modell rechnen, Istwerte und ConveyorPwm schreiben. Geänderte
/// Parameter gehen 2 s nach der letzten Änderung an den Log-Thread (store_pending_changes()).
void cycle(std::uint32_t now) noexcept;
/// Log-Thread: schreibt die Parameter, wenn sie zum Speichern anstehen (blockiert, solange der Flash löscht).
void store_pending_changes() noexcept;

}  // namespace fcu::fu20
