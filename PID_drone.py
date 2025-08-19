import time
import matplotlib.pyplot as plt

#Add anti-windup and filter - Geniiiiiiiiiii

class PID_drone:


    def __init__(self,setPoint,Kp,Ki,Kd,cycleTime,prevError,I,D):
        self.setPoint = setPoint
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.cycleTime = cycleTime
        self.prevError = prevError
        prevError = 0
        self.I = I
        self.D = D

    
    
    def setNewError(self, error):
       self.prevError = error


    def computeOutput(self,currentValue):
        cycleTime = 1
        error = self.setPoint - currentValue
        P = self.Kp * error
        self.I = self.I + self.Ki * error * self.cycleTime
        self.D = self.Kd * (error - self.prevError)/self.cycleTime
        controlSignal = P + self.I + self.D
        return controlSignal

    def plotCurrentVal(self,Values):
        plt.plot(Values, label='Current Value')
        plt.axhline(y=self.setPoint, color='r', linestyle='--', label='Set Point')
        plt.xlabel('Time')
        plt.ylabel('Value')
        plt.title('PID Control Signal')
        plt.legend()
        plt.show()


if __name__ == "__main__":
    pid = PID_drone(30, 1, 0.1, 0.1, 0.1, 0,0,0)
    currentVal = 1
    maxCycles = 1000
    amountOfCycles = 0
    listOutputs = []
    
    while amountOfCycles<maxCycles:
        initError = pid.setPoint - currentVal
        output = pid.computeOutput(currentVal)
        currentVal = currentVal + (output*0.01)
        print(f"The new currentValue is {currentVal}")
        amountOfCycles += 1
        print(f"Total cycles: {amountOfCycles}")
        pid.setNewError(initError)  
        time.sleep(0.1)
        listOutputs.append(currentVal)

    print(f"Final value is {currentVal} your goal value was {pid.setPoint}")
    print("Im trying GIT:)")
    print("Trying commit again")
    pid.plotCurrentVal(listOutputs)

