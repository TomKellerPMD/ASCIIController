#This code is an example of a python host sending ascii commands 
#to User Code.  ASCIIController.c is the companion code which runs on the CME device. 


import serial
import time

command_delay = 0.05 #seconds
ser = serial.Serial('COM5',baudrate=115200, timeout= 0.20)

ser.write("POS X 10000\n".encode('ascii'))
time.sleep(command_delay)
ser.write("VEL X 1000\n".encode('ascii'))
time.sleep(command_delay)
ser.write("ACC X 1000\n".encode('ascii'))
time.sleep(command_delay)
ser.write("UPDATE X\n".encode('ascii'))
time.sleep(command_delay)

ser.write("STATUS X\n".encode('ascii'))
#STATUS will return 2 lines.
raw_data = ser.readline()
print(raw_data.decode('ascii').strip());
raw_data = ser.readline()
print(raw_data.decode('ascii').strip());


ser.write("HELP\n".encode('ascii'))
raw_data = ser.readline()
print(raw_data.decode('ascii').strip());
raw_data = ser.readline()
print(raw_data.decode('ascii').strip());

ser.write("PICK 4\n".encode('ascii'))
   
   

ser.close()


