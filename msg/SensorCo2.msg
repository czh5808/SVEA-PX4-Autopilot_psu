# CO2 concentration, temperature and relative humidity from a CO2 sensor (e.g. Sensirion SCD4x)

uint64 timestamp          # [us] Time since system start
uint64 timestamp_sample   # [us] Time the measurement was read from the sensor

uint32 device_id          # [-] Unique device ID for the sensor that does not change between power cycles

uint16 co2                # [ppm] CO2 concentration
float32 temperature       # [degC] Temperature
float32 humidity          # [%] Relative humidity
