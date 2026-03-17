#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import math
import random

PythonGateways = 'pythonGateways/'
sys.path.append(PythonGateways)

import VsiCommonPythonApi as vsiCommonPythonApi
import VsiCanPythonGateway as vsiCanPythonGateway


class MySignals:
	def __init__(self):
		# Inputs
		self.v = 0
		self.w = 0

		# Outputs
		self.x = 0
		self.y = 0
		self.theta = 0


# Start of user custom code region. Please apply edits only within these regions:  Global Variables & Definitions
failure_threshold = 2.0
failure_detected = False
# Robot state variables
x_state = 0.0
y_state = 1.0     # initial lateral offset (important for experiments)
theta_state = 0.0
disturbance_force = 0.2
# Sensor noise parameters
# Noise level selector
NOISE_LEVEL = 2

if NOISE_LEVEL == 1:
	pos_noise_std = 0.002
	theta_noise_std = 0.001
elif NOISE_LEVEL == 2:
	pos_noise_std = 0.01
	theta_noise_std = 0.005
else:
	pos_noise_std = 0.03
	theta_noise_std = 0.02


# End of user custom code region. Please don't edit beyond this point.


class Simulator:

	def __init__(self, args):
		self.componentId = 0
		self.localHost = args.server_url
		self.domain = args.domain
		self.portNum = 50101
        
		self.simulationStep = 0
		self.stopRequested = False
		self.totalSimulationTime = 0
        
		self.receivedNumberOfBytes = 0
		self.receivedPayload = []
		self.mySignals = MySignals()

		# Start of user custom code region. Please apply edits only within these regions:  Constructor

		# Initialize robot state
		self.mySignals.x = x_state
		self.mySignals.y = y_state
		self.mySignals.theta = theta_state

		# End of user custom code region. Please don't edit beyond this point.



	def mainThread(self):
		dSession = vsiCommonPythonApi.connectToServer(self.localHost, self.domain, self.portNum, self.componentId)
		vsiCanPythonGateway.initialize(dSession, self.componentId)
		try:
			vsiCommonPythonApi.waitForReset()

			# Start of user custom code region. Please apply edits only within these regions:  After Reset

			print("Simulator initialized with lateral offset y =", self.mySignals.y)

			# End of user custom code region. Please don't edit beyond this point.

			self.updateInternalVariables()

			if(vsiCommonPythonApi.isStopRequested()):
				raise Exception("stopRequested")

			nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

			while(vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime):

				# Start of user custom code region. Please apply edits only within these regions:  Inside the while loop

				# Convert simulation step from ns to seconds
				dt = self.simulationStep * 1e-9

				global x_state, y_state, theta_state, failure_detected

				# Robot kinematic model
				# random disturbance
				if random.random() < 0.3:
					dv = random.uniform(-disturbance_force, disturbance_force)
					dw = random.uniform(-disturbance_force, disturbance_force)
				else:
					dv = 0
					dw = 0

				v_dist = self.mySignals.v + dv
				w_dist = self.mySignals.w + dw

				x_state = x_state + v_dist * math.cos(theta_state) * dt
				y_state = y_state + v_dist * math.sin(theta_state) * dt
				theta_state = theta_state + w_dist * dt

				# Normalize theta to [-pi, pi] to prevent controller wrap-around errors
				theta_state = math.atan2(math.sin(theta_state), math.cos(theta_state))
				# occasional strong disturbance
				if random.random() < 0.01:
					theta_state += random.uniform(-0.3, 0.3)
					theta_state = math.atan2(math.sin(theta_state), math.cos(theta_state))

				# Add sensor noise
				x_meas = x_state + random.gauss(0, pos_noise_std)
				y_meas = y_state + random.gauss(0, pos_noise_std)
				theta_meas = theta_state + random.gauss(0, theta_noise_std)

				# Update signals
				self.mySignals.x = x_meas
				self.mySignals.y = y_meas
				self.mySignals.theta = theta_meas
				# detect failure
				if abs(y_state) > failure_threshold:
					failure_detected = True
				# End of user custom code region. Please don't edit beyond this point.


				self.updateInternalVariables()

				if(vsiCommonPythonApi.isStopRequested()):
					raise Exception("stopRequested")

				signalNumBytes = 8
				receivedData = vsiCanPythonGateway.recvVariableFromCanPacket(signalNumBytes, 0, 64, 50)
				self.mySignals.v, receivedData = self.unpackBytes('d', receivedData, self.mySignals.v)

				signalNumBytes = 8
				receivedData = vsiCanPythonGateway.recvVariableFromCanPacket(signalNumBytes, 0, 64, 60)
				self.mySignals.w, receivedData = self.unpackBytes('d', receivedData, self.mySignals.w)


				# Start of user custom code region. Please apply edits only within these regions:  Before sending the packet

				# Clamp unrealistic commands
				self.mySignals.v = max(min(self.mySignals.v, 2.0), -2.0)
				self.mySignals.w = max(min(self.mySignals.w, 4.0), -4.0)

				# End of user custom code region. Please don't edit beyond this point.


				vsiCanPythonGateway.setCanId(10)
				vsiCanPythonGateway.setCanPayloadBits(self.packBytes('d', self.mySignals.x), 0, 64)
				vsiCanPythonGateway.setDataLengthInBits(64)
				vsiCanPythonGateway.sendCanPacket()

				vsiCanPythonGateway.setCanId(20)
				vsiCanPythonGateway.setCanPayloadBits(self.packBytes('d', self.mySignals.y), 0, 64)
				vsiCanPythonGateway.setDataLengthInBits(64)
				vsiCanPythonGateway.sendCanPacket()

				vsiCanPythonGateway.setCanId(30)
				vsiCanPythonGateway.setCanPayloadBits(self.packBytes('d', self.mySignals.theta), 0, 64)
				vsiCanPythonGateway.setDataLengthInBits(64)
				vsiCanPythonGateway.sendCanPacket()


				# Start of user custom code region. Please apply edits only within these regions:  After sending the packet

				# End of user custom code region. Please don't edit beyond this point.


				print("\n+=simulator+=")
				print("  VSI time:", vsiCommonPythonApi.getSimulationTimeInNs(), "ns")
				print("  Inputs:")
				print("\tv =", self.mySignals.v)
				print("\tw =", self.mySignals.w)
				print("  Outputs:")
				print("\tx =", self.mySignals.x)
				print("\ty =", self.mySignals.y)
				print("\ttheta =", self.mySignals.theta)
				print("\n")

				self.updateInternalVariables()

				if(vsiCommonPythonApi.isStopRequested()):
					raise Exception("stopRequested")

				nextExpectedTime += self.simulationStep

				if(vsiCommonPythonApi.getSimulationTimeInNs() >= nextExpectedTime):
					continue

				if(nextExpectedTime > self.totalSimulationTime):
					remainingTime = self.totalSimulationTime - vsiCommonPythonApi.getSimulationTimeInNs()
					vsiCommonPythonApi.advanceSimulation(remainingTime)
					break

				vsiCommonPythonApi.advanceSimulation(nextExpectedTime - vsiCommonPythonApi.getSimulationTimeInNs())

		except Exception as e:
			if str(e) == "stopRequested":
				print("Terminate signal received")
				vsiCommonPythonApi.advanceSimulation(self.simulationStep + 1)
			else:
				print(f"Error: {str(e)}")
		except:
			vsiCommonPythonApi.advanceSimulation(self.simulationStep + 1)



	def packBytes(self, signalType, signal):
		if isinstance(signal, list):
			return struct.pack(f'={len(signal)}{signalType}', *signal)
		else:
			return struct.pack(f'={signalType}', signal)


	def unpackBytes(self, signalType, packedBytes, signal = ""):
		numBytes = struct.calcsize(signalType)
		unpackedVariable = struct.unpack(f'={signalType}', packedBytes[0:numBytes])[0]
		packedBytes = packedBytes[numBytes:]
		return unpackedVariable, packedBytes


	def updateInternalVariables(self):
		self.totalSimulationTime = vsiCommonPythonApi.getTotalSimulationTime()
		self.stopRequested = vsiCommonPythonApi.isStopRequested()
		self.simulationStep = vsiCommonPythonApi.getSimulationStep()



def main():
	inputArgs = argparse.ArgumentParser(" ")
	inputArgs.add_argument('--domain', metavar='D', default='AF_UNIX')
	inputArgs.add_argument('--server-url', metavar='CO', default='localhost')

	args = inputArgs.parse_args()
                      
	simulator = Simulator(args)
	simulator.mainThread()



if __name__ == '__main__':
	main()