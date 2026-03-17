#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import math

PythonGateways = 'pythonGateways/'
sys.path.append(PythonGateways)

import VsiCommonPythonApi as vsiCommonPythonApi
import VsiCanPythonGateway as vsiCanPythonGateway


class MySignals:
	def __init__(self):
		# Inputs
		self.x = 0
		self.y = 0
		self.theta = 0

		# Outputs
		self.v = 0
		self.w = 0


# Start of user custom code region. Please apply edits only within these regions:  Global Variables & Definitions
# Path mode
CURVED_MODE = True

# curvature parameters
A = 0.5      # amplitude (meters)
k = 0.3      # curvature frequency
# PID gains
Kp = 2
Ki = 0
Kd = 0.3
Ktheta = 1.0
Kff = 1.0

# Reference path (straight line y = 0)
y_ref = 0.0
theta_ref = 0.0
theta_dot_ref = 0.0

# PID states
Iy = 0.0
prev_error = 0.0

# Constant forward velocity
v_cmd = 0.8

# End of user custom code region. Please don't edit beyond this point.


class Controller:

	def __init__(self, args):
		self.componentId = 1
		self.localHost = args.server_url
		self.domain = args.domain
		self.portNum = 50102
        
		self.simulationStep = 0
		self.stopRequested = False
		self.totalSimulationTime = 0
        
		self.receivedNumberOfBytes = 0
		self.receivedPayload = []
		self.mySignals = MySignals()

		# Start of user custom code region. Please apply edits only within these regions:  Constructor

		self.mySignals.v = v_cmd
		self.mySignals.w = 0

		# End of user custom code region. Please don't edit beyond this point.



	def mainThread(self):
		dSession = vsiCommonPythonApi.connectToServer(self.localHost, self.domain, self.portNum, self.componentId)
		vsiCanPythonGateway.initialize(dSession, self.componentId)
		try:
			vsiCommonPythonApi.waitForReset()

			# Start of user custom code region. Please apply edits only within these regions:  After Reset

			print("Controller started with PID gains:")
			print("Kp =", Kp, "Ki =", Ki, "Kd =", Kd)

			# End of user custom code region. Please don't edit beyond this point.

			self.updateInternalVariables()

			if(vsiCommonPythonApi.isStopRequested()):
				raise Exception("stopRequested")

			nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

			while(vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime):

				# Start of user custom code region. Please apply edits only within these regions:  Inside the while loop

				global Iy, prev_error

				dt = self.simulationStep * 1e-9

				# ----- reference path -----

				if CURVED_MODE:

					x = self.mySignals.x

					# curved reference path
					y_ref = A * math.sin(k * x)

					# path heading
					dy_dx = A * k * math.cos(k * x)
					theta_ref = math.atan(dy_dx)

					# path curvature (feedforward)
					d2y_dx2 = -A * k * k * math.sin(k * x)
					theta_dot_ref = v_cmd * d2y_dx2 / (1 + dy_dx**2)

				else:

					y_ref = 0.0
					theta_ref = 0.0
					theta_dot_ref = 0.0


				# ----- tracking errors -----

				e_y = y_ref - self.mySignals.y
				# heading error with angle wrapping
				e_theta = theta_ref - self.mySignals.theta
				e_theta = math.atan2(math.sin(e_theta), math.cos(e_theta))
				# integral
				Iy = Iy + e_y * dt
				Iy = max(min(Iy, 2.0), -2.0)
				# derivative
				de_y = (e_y - prev_error) / dt if dt > 0 else 0

				prev_error = e_y

				# steering feedback
				w_fb = Kp * e_y + Ki * Iy + Kd * de_y + Ktheta * e_theta

				# feedforward
				w_ff = Kff * theta_dot_ref

				# total command
				w_cmd = w_fb + w_ff

				# saturation
				w_cmd = max(min(w_cmd, 4.0), -4.0)

				# outputs
				self.mySignals.v = v_cmd
				self.mySignals.w = w_cmd


				# End of user custom code region. Please don't edit beyond this point.


				self.updateInternalVariables()

				if(vsiCommonPythonApi.isStopRequested()):
					raise Exception("stopRequested")

				signalNumBytes = 8
				receivedData = vsiCanPythonGateway.recvVariableFromCanPacket(signalNumBytes, 0, 64, 10)
				self.mySignals.x, receivedData = self.unpackBytes('d', receivedData, self.mySignals.x)

				signalNumBytes = 8
				receivedData = vsiCanPythonGateway.recvVariableFromCanPacket(signalNumBytes, 0, 64, 20)
				self.mySignals.y, receivedData = self.unpackBytes('d', receivedData, self.mySignals.y)

				signalNumBytes = 8
				receivedData = vsiCanPythonGateway.recvVariableFromCanPacket(signalNumBytes, 0, 64, 30)
				self.mySignals.theta, receivedData = self.unpackBytes('d', receivedData, self.mySignals.theta)


				# Start of user custom code region. Please apply edits only within these regions:  Before sending the packet

				# End of user custom code region. Please don't edit beyond this point.


				vsiCanPythonGateway.setCanId(50)
				vsiCanPythonGateway.setCanPayloadBits(self.packBytes('d', self.mySignals.v), 0, 64)
				vsiCanPythonGateway.setDataLengthInBits(64)
				vsiCanPythonGateway.sendCanPacket()

				vsiCanPythonGateway.setCanId(60)
				vsiCanPythonGateway.setCanPayloadBits(self.packBytes('d', self.mySignals.w), 0, 64)
				vsiCanPythonGateway.setDataLengthInBits(64)
				vsiCanPythonGateway.sendCanPacket()


				print("\n+=controller+=")
				print("VSI time:", vsiCommonPythonApi.getSimulationTimeInNs(), "ns")
				print("Inputs: x =", self.mySignals.x, " y =", self.mySignals.y, " theta =", self.mySignals.theta)
				print("Outputs: v =", self.mySignals.v, " w =", self.mySignals.w)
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
	inputArgs.add_argument('--domain', default='AF_UNIX')
	inputArgs.add_argument('--server-url', default='localhost')

	args = inputArgs.parse_args()
                      
	controller = Controller(args)
	controller.mainThread()


if __name__ == '__main__':
	main()