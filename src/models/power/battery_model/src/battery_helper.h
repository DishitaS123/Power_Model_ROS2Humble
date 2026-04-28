#ifndef BATTERY_HELPER_H
#define BATTERY_HELPER_H

/**
   * @brief Calculates bus voltage based off battery voltage, battery resistance, and total power draw
   *
   * @param Vbatt Battery voltage (Volts)
   * @param Rbatt Resistance of battery (Ohms)
   * @param PowerDrawCallBack Power draw retrieved from subscribing to message (Watts)
   *
   * @return Bus voltage in Volts
   */
double bus_voltage_calculation(double Vbatt, double Rbatt, double PowerDrawCallBack);

#endif // BATTERY_HELPER_H
