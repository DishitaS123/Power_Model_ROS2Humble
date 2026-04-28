#include <cmath>
#include "battery_helper.h"
#include "battery.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

double bus_voltage_calculation(double Vbatt, double Rbatt, double PowerDrawCallBack)
{

  double bus_voltage;

  double pack_voltage = 4.0 * Vbatt;
  double internal_resistance = 4.0 * Rbatt;

  double batt_pack_req =
    (pack_voltage * pack_voltage) - 4.0 * internal_resistance * PowerDrawCallBack;

  if (batt_pack_req < 0.0) {
    bus_voltage = 0.0;
  } else {
    bus_voltage = 0.5 * (pack_voltage + sqrt(batt_pack_req));
  }
  return bus_voltage;

}

double BatteryNode::bus_voltage_calculation(double Vbatt, double Rbatt, double PowerDrawCallBack)
{
  return ::bus_voltage_calculation(Vbatt, Rbatt, PowerDrawCallBack);
}
