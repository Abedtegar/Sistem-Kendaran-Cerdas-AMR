import sim
import sys
import numpy as np
import keyboard
import time
import m_p3dx as p3dx

def connect():
    sim.simxFinish(-1) # just in case, close all opened connections

    clientID=sim.simxStart('127.0.0.1',1998,True,True,5000,5) # Connect to CoppeliaSim

    if clientID!=-1:
        print ('Connected to remote API server')
    else:
        print ('Failed connecting to remote API server')
        sys.exit('Could not connect')

    return clientID

def getObjectHandle(clientID, objectName):
    return sim.simxGetObjectHandle(clientID, objectName, sim.simx_opmode_blocking)[1]

def getObjectPosition(clientID, objectHandle):
    _, position = sim.simxGetObjectPosition(clientID, objectHandle, -1, sim.simx_opmode_oneshot)
    _, orientation = sim.simxGetObjectOrientation(clientID, objectHandle, -1, sim.simx_opmode_oneshot)   
    ret_pos = np.array([position[0], position[1], orientation[2]])

    return ret_pos



def calculatePose(robot_pos, disc_pos, KP):
    #? Calculate the error
    error = np.array([disc_pos[0] - robot_pos[0], disc_pos[1] - robot_pos[1], disc_pos[2] - robot_pos[2]])

    #? Make sure the error is between -pi and pi
    if error[2] > np.pi:
        error[2] = error[2] - 2*np.pi
    elif error[2] < -np.pi:
        error[2] = error[2] + 2*np.pi

    #? Calculate the angle
    angle = np.arctan2(error[1], error[0]) - robot_pos[2]
    #? Make sure the angle is between -pi and pi
    if angle > np.pi:
        angle = angle - 2*np.pi
    elif angle < -np.pi:
        angle = angle + 2*np.pi

 
   
    #? Physical parameters
    WheelRadius = 0.0975
    WidthBody = 0.28

    #? Matrix Forward Kinematics
    M_FK = np.array([[WheelRadius/2 * np.cos(robot_pos[2]),     WheelRadius/2 * np.cos(robot_pos[2])],
                     [WheelRadius/2 * np.sin(robot_pos[2]),     WheelRadius/2 * np.sin(robot_pos[2])],
                     [WheelRadius/(2*WidthBody),               -WheelRadius/(2*WidthBody)           ]
                    ])
    
    #? Matrix Pseudo Inverse
    M_PI = np.linalg.pinv(M_FK)

    #? Calculate the velocity
    error[0] = error[0] * KP[0]
    error[1] = error[1] * KP[1]

    #? Calculate distance
    distance = np.sqrt(error[0]**2 + error[1]**2)
    
    if distance > 0.03:
        omega = angle * KP[2]
    else:
        omega = error[2] * KP[2]

    #? Make sure the omega is between -pi and pi
    if omega > np.pi:
        omega = omega - 2*np.pi
    elif omega < -np.pi:
        omega = omega + 2*np.pi




    vel = np.dot(M_PI, np.array([error[0], error[1], omega]))

    #? return the velocity
    return vel


def _max(s1,s2):
    if s1 > s2:
        return s1
    else:
        return s2
    
def speed_normalization(speed_input,vnorm):
    q_max  = _max(speed_input[0], speed_input[1])

    speed_norm_out = np.zeros(2)

    if q_max > vnorm:
        speed_norm_out[0] = (vnorm / q_max) * speed_input[0]
        speed_norm_out[1] = (vnorm / q_max) * speed_input[1]

    else:
        speed_norm_out[0] = speed_input[0]
        speed_norm_out[1] = speed_input[1]

    return speed_norm_out




## ------------ Main Program ----------------
print('Main Program Started')

#? Connect to the simulator
clientID = connect()

#? Get the position handle
positionHandle = p3dx.getPositionHandle(clientID)
discHandle = getObjectHandle(clientID, 'Disc')
motorHandle = p3dx.getMotorHandle(clientID)


time_prev = time.time()
firstRun = 0

MaxSpeed = [3.0, 3.0]
_WheelVel = [0.0, 0.0]



## ---------- Routine 100 Hz ----------------
while True:

    if(time.time() - time_prev > 0.02):
        time_prev = time.time()

        #? Get the position
        robot_pos = p3dx.getPosition(clientID, positionHandle)
        disc_pos = getObjectPosition(clientID, discHandle)

        WheelVel = calculatePose(robot_pos, disc_pos, [0.15, 0.15, 0.33])

        #? Speed Normalization
        WheelVel = speed_normalization(WheelVel, 3.0)


            

        #? Acceleration and Deceleration
        _WheelVel[0] = _WheelVel[0] * 0.85 + WheelVel[0] * 0.15
        _WheelVel[1] = _WheelVel[1] * 0.85 + WheelVel[1] * 0.15

        p3dx.setWheelVel(clientID, motorHandle, _WheelVel)


        print("%.2f %.2f %.2f || %.2f %.2f %.2f" % (robot_pos[0], robot_pos[1], robot_pos[2], disc_pos[0], disc_pos[1], disc_pos[2]))

        

    #? Press q to quit
    if keyboard.is_pressed('q'):    
        p3dx.setWheelVel(clientID, motorHandle, [0.0, 0.0])
        #? Stop the simulation
        sim.simxFinish
        break
    

p3dx.setWheelVel(clientID, motorHandle, [0.0, 0.0])
#? Stop the simulation
sim.simxFinish
print('Main Program Ended')



