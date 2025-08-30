import time

from machine import Pin
import xbee

PB_START = 0
PB_STOP = 0

T_D = 100
T_F = 10000
T_S = 3600000

lastStart = 0
lastStop = 0

timeActive = 0
timeFirstActive = 0

timeOff = 0
timeFirstOff = 0

state = 0	#0:OFF, 1:START, 2: STOP, 3:FAULT

stateChanged = False

startState = 1
stopState = 1

data = (
0x6E,	#0:OFF
0x65,	#1:START,
0x66	#2:STOP
)

while True:
    loop()

def initIO():
    PB_START = Pin(Pin.board.P0, Pin.IN, Pin.PULL_UP)
    PB_STOP = Pin(Pin.board.P1, Pin.IN, Pin.PULL_UP)

def setup():
    initIO()

def loop():
    readStop()
    readStart()
    updateState()
	
    if(stateChanged == False)
        return
	
    sendCommand(state)
	
def sendCommand(s):
    xbee.transmit(xbee.ADDR_BROADCAST,bytes(data[s]))

def readStart():
    if(time.ticks_diff(time.tick_ms(),lastStart)<T_D) return
	
    lastStart = time.tick_ms()
    startState = PB_START.value()
	
def readStop():
    if(time.ticks_diff(time.tick_ms(),lastStop)<T_D) return
	
    lastStop = time.tick_ms()
    stopState = PB_STOP.value()

def updateState():
    newState = state
	
    #If in fault state, ignore the active states & just check for off state
    if(state == 3):
        checkOffState(newState)
        return

    #Stop take priority
    if((stopState == 0) and (startState == 1)):
        newState = 2
        timeActive =  time.ticks_diff(time.tick_ms(),timeFirsActive)
        checkStateChange(newState)
        return

    #Then start
    if((startState == 0) and (stopState == 1))
        newState = 1
        timeOff = time.ticks_diff(time.tick_ms(),timeFirstActive)
        checkStateChange(newState)
        return

    #Then off
    checkOffState(newState)
	
	
def updateStateChange(newState):
  (stateChanged = False) if (newState==state) else (stateChanged = True)
  state = newState 
  
  if(stateChanged == False):return

  #If we just entered an active (start/stop) state, reset the timer
  activeState = ((state == 1) or (state == 2))
  offState = (state == 0)

  if(activeState == True): 
    timeFirstActive = time.tick_ms()
    timeActive = 0
  
    
  #If we just entered off state, reset the timer 
  if(state == 0):
    timeFirstOff = time.tick_ms()
    timeOff = 0

def checkOffState(newState):
  
  if((stopState==1) and (startState==1)):
    newState = 0
    timeOff =  time.ticks_diff(time.tick_ms(),timeFirsOff)
    updateStateChange(newState)
	return
  
  #Anything else is a fault
  newState = 3
  updateStateChange(newState)

def checkStartState(newState):
        if((startState==0) and (stopState==1)):
            newState = 1
            timeActive = time.ticks_diff(time.tick_ms(),timeFirstActive)
            checkStateChange(newState)
def checkStopState(newState):
        if((stopState==0) and (startState==1)):
            newState = 2
            timeActive = time.ticks_diff(time.tick_ms(),timeFirstActive)
            checkStateChange(newState
