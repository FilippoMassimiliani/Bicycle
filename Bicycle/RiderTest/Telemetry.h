#ifndef RIDERTEST_TELEMETRY_H
#define RIDERTEST_TELEMETRY_H

#include "IO_Struct.h"
#include "RiderTest.h"

namespace Bicycle {
class Telemetry {
  public:
    void GetTelemetry(ChronoOutputStruct& data, const std::shared_ptr<RiderTest>& riderTest) const;
    void GetStaticData(ChronoStaticDataStruct& data, const std::shared_ptr<RiderTest>& riderTest) const;
};
}  // namespace Bicycle
#endif
