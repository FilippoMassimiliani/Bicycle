#ifndef BICYCLE_VISUALIZATION_H
#define BICYCLE_VISUALIZATION_H

#include "chrono/assets/ChVisualSystem.h"

namespace Bicycle {
// Sole funzioni: nessuna ulteriore classe applicativa.
extern chrono::ChVisualSystem::Type vis_type;
void CreateVisualization();
// Restituisce false quando l'utente chiude la finestra.
bool UpdateVisualization();
}  // namespace Bicycle
#endif
