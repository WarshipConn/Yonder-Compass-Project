#!/usr/bin/env python3

import math
import rospy
from smbus2 import SMBus, i2c_msg #Do we have this import?
from std_msgs.msg import Float64

# --- RM3100 Register and I2C Constants ---
# Default I2C address for the RM3100 sensor
RM3100_ADDRESS = 0x20
# I2C Bus number (0 for older Pis, 1 for newer Pis. 1 is standard.)
I2C_BUS = 1 

# Register Definitions
RM3100_POLL_REG      = 0x00 # Initiate single measurement (Write only)
RM3100_CMM_REG       = 0x01 # Continuous Measurement Mode Register
RM3100_TMRC_REG      = 0x0B # Time Remaining in Continuous Measurement (Read only)

# Measurement Result Registers (9 bytes total: X, Y, Z - 3 bytes each)
RM3100_DATA_REG_START = 0x24 

# Cycle Count Registers (Configuration registers)
RM3100_CCX_LSB_REG   = 0x04 
RM3100_CCX_MSB_REG   = 0x05
# NOTE: CCY and CCZ often mirror CCX setting, but we set them explicitly.
RM3100_CCY_LSB_REG   = 0x06
RM3100_CCY_MSB_REG   = 0x07
RM3100_CCZ_LSB_REG   = 0x08
RM3100_CCZ_MSB_REG   = 0x09
RM3100_STATUS_REG    = 0x34 # Status Register (Data Ready)

# --- Configuration Values ---
# Cycle Count: Sets the number of magnetic field cycles to measure. 
# 200 (0xC8) is a good default for balanced resolution/speed.
# The value is 16-bit, written MSB then LSB.
CYCLE_COUNT_MSB = 0x00
CYCLE_COUNT_LSB = 0xC8 # 200 decimal

RM3100_SENSITIVITY = 76.9 #at 200 cycle count^^^, according to Gemini 
#(check for hallucinations later)

# CMM_REG settings for continuous measurement:
# 0b00000000 - CMM_REG reset value
# Bit 7 (DRDY_EN): 1 (Enable Data Ready interrupt on STATUS_REG)
# Bit 6 (TM_MODE): 0 (Not used for Continuous Mode)
# Bit 5: 0 (Reserved)
# Bit 4 (CME_Z): 1 (Enable Z axis measurement)
# Bit 3 (CME_Y): 1 (Enable Y axis measurement)
# Bit 2 (CME_X): 1 (Enable X axis measurement)
# Bit 1, 0 (CM_FREQ): 10 (Fastest measurement rate, 600Hz) 
CMM_CONFIG = 0b10011110 # 0x9E (Enable X,Y,Z, DRDY, Fast mode)

ROS_RATE = 30 #ripped from autonomous state machine main

COMPASS_TOPIC_NAME = "/mavros/global_position/compass_hdg"
compass_publisher = None

#helper functions:
#most significant byte, mid byte, least significant byte
def convert_24bit_signed(msb, mid, lsb):
    #format into unsigned 24-bit integer (3 bytes)
    raw = (msb << 16) | (mid << 8) | lsb
    #2c formatting
    if raw & 0x800000:
        return raw - 0x1000000 
    return raw

#setup for continuous xyz axis measure
def rm3100_setup(bus: SMBus):
    try:
        #set resolution for each axis
        bus.write_i2c_block_data(RM3100_ADDRESS, RM3100_CCX_LSB_REG, [CYCLE_COUNT_LSB, CYCLE_COUNT_MSB])
        bus.write_i2c_block_data(RM3100_ADDRESS, RM3100_CCY_LSB_REG, [CYCLE_COUNT_LSB, CYCLE_COUNT_MSB])
        bus.write_i2c_block_data(RM3100_ADDRESS, RM3100_CCZ_LSB_REG, [CYCLE_COUNT_LSB, CYCLE_COUNT_MSB])
    
        #set sensor in continuous read mode
        bus.write_byte_data(RM3100_ADDRESS, RM3100_CMM_REG, CMM_CONFIG)
    except Exception as e:
        print(f"ERROR: couldn't write to sensor. Error: {e}")
        return False

    return True

#takes in bus, returns raw data (tuple of raw xyz 24bit signed integers) and error message (if applicable)
def read_rm3100_data(bus: SMBus):
    #Reads the 9 bytes of measurement data (3 bytes per axis).
    try:
        status_reg = bus.read_byte_data(RM3100_ADDRESS, RM3100_STATUS_REG)
        
        if (status_reg & 0x80) == 0:
            #Data not ready
            return None, "Data not ready yet (DRDY flag not set)."
        #otherwise continue parse data
        
        # get the 9 bytes of data, 3 bytes for each xyz axis
        data = bus.read_i2c_block_data(RM3100_ADDRESS, RM3100_DATA_REG_START, 9)

        x_raw = convert_24bit_signed(data[0], data[1], data[2])
        y_raw = convert_24bit_signed(data[3], data[4], data[5])
        z_raw = convert_24bit_signed(data[6], data[7], data[8])

        return (x_raw, y_raw, z_raw), None
    
    except Exception as e:
        return None, f"I2C Read Error: {e}"


#takes in 24-bit signed raw data and return compass heading value in degrees here
#this function assumes input data is calibrated
#I don't even know how that'll work so Im just not doing it for now
def interpret_rm3100_data(rawData):
    x_raw, y_raw, z_raw = rawData
    #z axis data won't be used cause compass heading

    x_uT = x_raw / RM3100_SENSITIVITY
    y_uT = y_raw / RM3100_SENSITIVITY

    heading = math.atan2(x_uT, y_uT) #I think this gets the compass heading from North?
    #rad to deg
    heading = heading / math.pi * 180

    #not sure what format is most convenient so I'm going for this:
    return heading + 90 #0 degrees is north, 90 degrees is east, u can build the rest lol

    
#Main function, please check if this works as intended idk rasp pi
def init_and_run():
    bus = SMBus(I2C_BUS) #hopefully the import worked

    rate = rospy.Rate(ROS_RATE)

    compass_publisher = rospy.Publisher(
        COMPASS_TOPIC_NAME, Float64, queue_size=1)
    
    setup_success = rm3100_setup(bus)

    if not setup_success:
        return False #setup didn't work, don't start loop

    while not rospy.is_shutdown():
        rate.sleep()

        #put actual compiled compass data here

        #NOTE: DATA IS NOT CALIBRATED FOR MAG FIELD, TODO LATER
        heading = None

        raw, err = read_rm3100_data(bus)
        if (raw != None):
            heading = interpret_rm3100_data(raw)
            compass_publisher.publish(heading)
        else:
            print(err)
            #do something about error (though it usually should be just waiting for RM3100 to work?)


if __name__ == "__main__":
    init_and_run()
    
