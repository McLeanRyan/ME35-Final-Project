# Midterm
import machine
from machine import Pin, SoftI2C, PWM, ADC
import time
import math


# MOTOR CLASS
class Count(object):
    def __init__(self,A,B):
        self.A = Pin(A, Pin.IN)
        self.B = Pin(B, Pin.IN)
        self.counter = 0

        self.A.irq(self.cb,self.A.IRQ_FALLING|self.A.IRQ_RISING) #interrupt on line A
        self.B.irq(self.cb,self.B.IRQ_FALLING|self.B.IRQ_RISING) #interrupt on line B


    def cb(self,msg):
        other,inc = (self.B,1) if msg == self.A else (self.A,-1) #define other line and increment
        self.counter += -inc if msg.value()!=other.value() else  inc 
        
    def value(self):
        print(self.counter)
        return self.counter
class Motor(Count):
    def __init__(self,m1,m2, A, B):
        self.enc = Count(A,B)
        self.M1 = PWM(m1, freq=50, duty_u16=0)
        self.M2 = PWM(m2, freq=50, duty_u16=0)
        self.stop()
        
    def pos(self):
        print(self.enc.value())        
            
    def stop(self):
        self.M1.duty_u16(0) 
        self.M2.duty_u16(0) 

    def start(self, direction = 0, speed = 50):
        if direction:
            self.M1.duty_u16(int(speed*65535/100)) 
            self.M2.duty_u16(0)
        else:
            self.M1.duty_u16(0)
            self.M2.duty_u16(int(speed*65535/100))
            print("on")



Motor1 = Motor(14,27, 32,39) #first two are motor pins, last two are encoder pins
Motor2 = Motor(12,13, 33,32) #first two are motor pins, last two are encoder pins

 
def forward(speed):
#     print("forward")
    Motor1.start(1, speed)
    Motor2.start(1, speed)
def backward():
#     print("forward")
    Motor1.start(0, 25)
    Motor2.start(0, 25)
def soft_left():
#     print("soft left")
    Motor1.start(1, 10)
    Motor2.start(1, 50)
def soft_right():
#     print("soft right")
    Motor1.start(1, 50)
    Motor2.start(1, 10)
def hard_left():
#     print("soft left")
    Motor1.start(0, 50)
    Motor2.start(1, 50)
def hard_right():
#     print("soft right")
    Motor1.start(1, 50)
    Motor2.start(0, 50)
def stop():
#     print("soft right")
    Motor1.start(0, 0)
    Motor2.start(0, 0)
    
    
def drive(m1_speed, m2_speed):
    # Positive = forward, negative = backward, 0 = stop. Range -100 to 100.
    for motor, s in ((Motor1, m1_speed), (Motor2, m2_speed)):
        s = max(-100, min(100, s))        # clamp to valid range
        if s == 0:
            motor.stop()
        else:
            motor.start(1 if s > 0 else 0, abs(s))
    
forward(10)
    
    
