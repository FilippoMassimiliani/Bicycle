#ifndef BICYCLE_TELEMETRY_H
#define BICYCLE_TELEMETRY_H

#include "IO_Struct.h"
#include "Bicycle.h"

namespace Bicycle {
class Telemetry {
  public:
    void GetTelemetry(ChronoOutputStruct& data, const std::shared_ptr<Bicycle>& bicycle) const;
    void GetStaticData(ChronoStaticDataStruct& data, const std::shared_ptr<Bicycle>& bicycle) const;
};
}  // namespace Bicycle
#endif
