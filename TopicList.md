# Power System Topics

## Electrical Loads

| Topic | Description |
|-------|-------------|
| `/electric_load_w_camera_w` | Camera power consumption |
| `/electric_load_w_flight_computer_w` | Flight computer power draw |
| `/electric_load_w_heater_w` | Heater power consumption |
| `/electric_load_w_payload_computer_w` | Payload computer power draw |
| `/electric_load_w_science_instrument_w` | Science instrument power consumption |

## External Electrical Loads

| Topic | Description |
|-------|-------------|
| `/motor_bl_power_draw_w` | Back left motor power consumption |
| `/motor_br_power_draw_w` | Back right motor power consumption |
| `/motor_fl_power_draw_w` | Front left motor power consumption |
| `/motor_fr_power_draw_w` | Front right motor power consumption |

## Solar Panels and Umbilical Power Connection

| Topic | Description |
|-------|-------------|
| `/left_panel_dust_coverage` | Dust coverage of left solar panel |
| `/left_panel_sun_angle_rad` | Sun angle of left solar panel |
| `/right_panel_dust_coverage` | Dust coverage of right solar panel |
| `/right_panel_sun_angle_rad` | Sun angle of right solar panel |
| `/umbilical_power_dust_coverage` | Dust coverage of umbilical power connection |
| `/umbilical_power_sun_angle_rad` | Sun angle of umbilical power connection |
| `/solar_and_umbilical_power_w` | Solar panel and umbilical power generation |

## Power Aggregation and Battery

| Topic | Description |
|-------|-------------|
| `/total_power_draw_w` | Total system power consumption |
| `/voltage_rails_on_off_control` | Voltage rail controls |
| `/voltage_rails_on_off_feedback` | Output of voltage rail controls |
| `/power_rail_distribution_v_a` | Distribution of voltage rail Volts and power in Amps |
| `/power_draw_on_rails_w` | Power draw on each rail |
| `/remaining_capacity_J` | Remaining capacity of battery |
| `/bus_voltage_v` | Calculated bus voltage in Volts |

## Faults
| Topic | Description |
|-------|-------------|
| `/fault_status` | Status of faults |
| `/fault_value` | Fault value from fault injection |

## System Topics

| Topic | Description |
|-------|-------------|
| `/parameter_events` | Num topics |
| `/rosout` | ROS output |
| `/clock` | Clock in ROS |

---

### Naming Conventions
- All power values published in **Watts (W)** must have _w suffix
- Loads use prefix: `/electric_load_w_*`
- Power generation: `/solar_panel_w`
- System sum: `/total_power_draw_w`