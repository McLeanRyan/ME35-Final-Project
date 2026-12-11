import bluetooth
import time
from machine import Pin, ADC


button_a = Pin(34, Pin.IN)

NAME = b"ESPGrace" # you can choose your name
ID_low = 0xFF    # change these to your company ID - 2 bytes
ID_high = 0xFF

ble = bluetooth.BLE()
ble.active(True)

last_state = None


class GroveThumbJoystick:
    def __init__(self, channelX, channelY):
        self.adcX = ADC(Pin(channelX))
        self.adcY = ADC(Pin(channelY))

        # Configure ADC resolution and input range
        self.adcX.width(ADC.WIDTH_12BIT)
        self.adcY.width(ADC.WIDTH_12BIT)

        self.adcX.atten(ADC.ATTN_11DB)
        self.adcY.atten(ADC.ATTN_11DB)

    @property
    def value(self):
        return self.adcX.read(), self.adcY.read()


Grove = GroveThumbJoystick

# Change these pins to match your wiring
JOYSTICK_X_PIN = 25
JOYSTICK_Y_PIN = 26

sensor = GroveThumbJoystick(
    JOYSTICK_X_PIN,
    JOYSTICK_Y_PIN
)
state = 0
state_y = 0
while True:
    x, y = sensor.value
    print(x, y)
#     state = button_a.value()
#     if state != last_state:
#     pr    int(x, y)
    if y >= 2500:
        state_y = 1
    elif (y < 2500) and (y > 1300):
        state_y = 0
    else:
        state_y = 2 #backward
    if x >= 2500 and x < 4000:
        state_x = 4
    elif x < 2500 and x > 1300:
        state_x = 0
    elif x <= 1300:
        state_x = 3
    else:
        print("received Red")
#             
        
        
        
                
#         middle = 1930ish 1900
#         up = 1930 850
#         down 1930 2960
#         right 2950
#         left 870
        
        # expect to see this format
        # number of bytes, type and data when dealing with BLE
    state = 0
#     print(state_x, state_y)
    if state_x >= state_y:
        state = state_x
    else:
        state = state_y

    print(state, " state")
    name_field = bytes([len(NAME) + 1, 0x09]) + NAME
    mfg_field_x = bytes([4, 0xFF, ID_low, ID_high, state]) # 0xFF says it contains data
    #advertise the data once every 100ms. until you stop the code 
    ble.gap_advertise(100_000, name_field + mfg_field_x, connectable=False)
    time.sleep_ms(20)

