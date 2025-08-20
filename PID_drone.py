import time
import matplotlib.pyplot as plt
import config



#Add anti-windup and filter
#Safety measures?

#Look into real-time plotting
#Implemen Pandas
#Simlate PWM?

class PID_drone:

    def __init__(self,setPoint,Kp,Ki,Kd,cycleTime,prevError = 0,I = 0,D = 0,currentVal = 0, tau = 1):
        self.setPoint = setPoint
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.currentVal = currentVal
        self.cycleTime = cycleTime
        self.I = I
        self.D = D
        self.tau = tau
        self.prevError = prevError

        self.minOutput = -1000
        self.maxOutput = 1000
        self.isSaturated = False
    

    def clampFunction(self,output):
        
        #This is made easy by pythons clamp funtion but I want to do myself for learning
        if output < self.minOutput or output > self.maxOutput:
            self.isSaturated = True
            if output < self.minOutput:
                output = self.minOutput
        
            if output > self.maxOutput:
                output = self.maxOutput
        
        return output
    
    def setNewError(self, error):
       self.prevError = error


    def computeOutput(self,currentValue):
        #The lowpass is weighting the previous value to the current value to eliminate spikes etc
        alpha = 0.9
        Dprev = self.D
        error = self.setPoint - currentValue
        P = self.Kp * error
        
        if self.isSaturated:
            self.I = self.I
        else:  
            self.I = self.I + self.Ki * error * self.cycleTime

        self.D = self.Kd * (error - self.prevError)/self.cycleTime
        lowpassD = alpha * Dprev + (1 - alpha) * self.D
        controlSignal = P + self.I + lowpassD
        return self.clampFunction(controlSignal)

    def overshoot(self,currentValList):
        maxVal = 0
        for i in currentValList:
            if i>maxVal:
                maxVal = i
        if maxVal > self.setPoint:
            print("The system overshot the set point by:", maxVal - self.setPoint)
        else:
            print("The system did not overshoot the set point.")
        return maxVal


    def plotCurrentVal(self,Values):
        plt.plot(Values, label='Current Value')
        plt.axhline(y=self.setPoint, color='r', linestyle='--', label='Set Point')
        plt.xlabel('Time')
        plt.ylabel('Value')
        plt.title('PID Control Signal')
        plt.legend()
        plt.show()
    
    
    


if __name__ == "__main__":
    #pid = PID_drone(30, 1, 0.1, 0.1, 0.1, 0,0,0,0.1,1)
    pid = PID_drone(
        setPoint=config.SETPOINT,
        Kp=config.KP,
        Ki=config.KI,
        Kd=config.KD,
        cycleTime=config.DT,
        tau=config.TAU
    )
    pi = PID_drone(
        setPoint=config.SETPOINT,
        Kp=config.KP,
        Ki=config.KI,
        Kd=0,
        cycleTime=config.DT,
        tau=config.TAU
    )
    maxCycles = config.MAX_CYCLES
    amountOfCycles = 0
    listOutputsPID = []
    listOutputsPI = []
    
    while amountOfCycles<maxCycles:
        initErrorPID = pid.setPoint - pid.currentVal
        initErrorPI = pi.setPoint - pi.currentVal
        outputPID = pid.computeOutput(pid.currentVal)
        outputPI = pi.computeOutput(pi.currentVal)
        pid.currentVal += (pid.cycleTime / pid.tau) * (outputPID - pid.currentVal)
        pi.currentVal += (pi.cycleTime / pi.tau) * (outputPI - pi.currentVal)
        print(f"The new currentValue is {pid.currentVal} for PID")
        print(f"The new currentValue is {pi.currentVal} for PI")
        amountOfCycles += 1
        print(f"Total cycles: {amountOfCycles}")
        pid.setNewError(initErrorPID)  
        pi.setNewError(initErrorPI)
        time.sleep(0.01)
        listOutputsPID.append(pid.currentVal)
        listOutputsPI.append(pi.currentVal)

    print(f"Final value is {pid.currentVal} your goal value was {pid.setPoint}")
    print(f"Final value is {pi.currentVal} your goal value was {pi.setPoint}")
    pid.overshoot(listOutputsPID)
    pi.overshoot(listOutputsPI)
    pid.plotCurrentVal(listOutputsPID)
    pi.plotCurrentVal(listOutputsPI)


