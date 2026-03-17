#!/usr/bin/env python3
from __future__ import print_function
import struct
import sys
import argparse
import math
import pygame
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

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


# Start of user custom code region. Please apply edits only within these regions:  Global Variables & Definitions

# Data logs
time_log = []
x_log = []
y_log = []
error_log = []


# Path mode (must match controller)
CURVED_MODE = True

# curved path parameters
A = 0.5
k = 0.3

# reference value
y_ref = 0
# Pygame settings
pygame.init()
screen = pygame.display.set_mode((800,600))
pygame.display.set_caption("Robot Path Tracking")

scale = 80
center_x = 400
center_y = 300

# End of user custom code region. Please don't edit beyond this point.


class Visualizer:

	def __init__(self, args):
		self.componentId = 2
		self.localHost = args.server_url
		self.domain = args.domain
		self.portNum = 50103
        
		self.simulationStep = 0
		self.stopRequested = False
		self.totalSimulationTime = 0
        
		self.receivedNumberOfBytes = 0
		self.receivedPayload = []
		self.mySignals = MySignals()

		# Start of user custom code region. Please apply edits only within these regions:  Constructor

		print("Visualizer initialized")

		# End of user custom code region. Please don't edit beyond this point.



	def mainThread(self):
		dSession = vsiCommonPythonApi.connectToServer(self.localHost, self.domain, self.portNum, self.componentId)
		vsiCanPythonGateway.initialize(dSession, self.componentId)
		try:
			vsiCommonPythonApi.waitForReset()

			# Start of user custom code region. Please apply edits only within these regions:  After Reset

			print("Starting visualization...")

			# End of user custom code region. Please don't edit beyond this point.

			self.updateInternalVariables()

			if(vsiCommonPythonApi.isStopRequested()):
				raise Exception("stopRequested")

			nextExpectedTime = vsiCommonPythonApi.getSimulationTimeInNs()

			while(vsiCommonPythonApi.getSimulationTimeInNs() < self.totalSimulationTime):

				# Start of user custom code region. Please apply edits only within these regions:  Inside the while loop

				for event in pygame.event.get():
					if event.type == pygame.QUIT:
						pygame.quit()

				# Compute error
				if CURVED_MODE:
					y_ref = A * math.sin(k * self.mySignals.x)
				else:
					y_ref = 0

				error = self.mySignals.y - y_ref

				# Time
				time_sec = vsiCommonPythonApi.getSimulationTimeInNs()*1e-9

				# Store logs
				time_log.append(time_sec)
				x_log.append(self.mySignals.x)
				y_log.append(self.mySignals.y)
				error_log.append(error)

				# Draw
				# 1. Clear the screen
				screen.fill((20,20,20))

				# 2. Compute camera offset
				# This offset shifts everything left as the robot moves right
				offset_x = center_x - (self.mySignals.x * scale)

				# 3. Draw reference path
				if CURVED_MODE:

					points = []

					for i in range(-400, 400):
						x_world = self.mySignals.x + i/scale
						y_world = A * math.sin(k * x_world)

						px = center_x + i
						py = int(center_y - y_world * scale)

						points.append((px, py))

					if len(points) > 1:
						pygame.draw.lines(screen, (255,0,0), False, points, 2)

				else:
					path_start_x = 0 + offset_x
					path_end_x = 5000 + offset_x
					pygame.draw.line(screen, (255,0,0), (path_start_x, center_y), (path_end_x, center_y), 2)

				# 4. Robot position
				# We lock the robot's horizontal position to the screen center
				px = int(center_x) 
				# Vertical position still reflects the lateral error (y)
				py = int(center_y - self.mySignals.y * scale)

				# Draw the robot
				pygame.draw.circle(screen, (0,255,0), (px, py), 8)

				# 5. Update display
				pygame.display.flip()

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


				print("\n+=visualizer+=")
				print("time:", vsiCommonPythonApi.getSimulationTimeInNs()*1e-9)
				print("x =", self.mySignals.x)
				print("y =", self.mySignals.y)
				print("theta =", self.mySignals.theta)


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


		# Start of user custom code region. Please apply edits only within these regions:  Protocol's callback function
# Start of user custom code region. Please apply edits only within these regions:  Protocol's callback function

		print("Saving results...")
		
		# Create the results directory if it doesn't exist
		import os
		results_path = os.path.join(os.path.dirname(__file__), "..", "results")
		if not os.path.exists(results_path):
			os.makedirs(results_path)

		df = pd.DataFrame({
		"time":time_log,
		"x":x_log,
		"y":y_log,
		"error":error_log
		})

		# Save using the absolute path derived above
		df.to_csv(os.path.join(results_path, "simulation_log.csv"), index=False)

		# Trajectory plot
		plt.figure()
		plt.plot(x_log, y_log, label="trajectory")
		if CURVED_MODE:
			x_vals = np.linspace(min(x_log), max(x_log), 500)
			y_vals = A * np.sin(k * x_vals)
			plt.plot(x_vals, y_vals, 'r--', label="reference path")
		else:
			plt.axhline(0, color="red", linestyle="--", label="path")		
		plt.xlabel("x (m)")
		plt.ylabel("y (m)")
		plt.title("Robot Trajectory")
		plt.grid()
		plt.legend()
		plt.savefig(os.path.join(results_path, "trajectory.png"))

		# Error plot
		plt.figure()
		plt.plot(time_log, error_log, color="red")
		plt.xlabel("Time (s)")
		plt.ylabel("Error (m)")
		plt.title("Lateral Error")
		plt.grid()
		plt.savefig(os.path.join(results_path, "error.png"))

		# KPI calculations [cite: 9, 23]
		overshoot = max(np.abs(error_log)) if error_log else 0
		steady_state = np.mean(error_log[-50:]) if len(error_log) > 50 else 0

		threshold = 0.05
		settling_time = "N/A"

		for i in range(len(error_log)):
			window = error_log[i:]
			if all(abs(e) < threshold for e in window):
				settling_time = time_log[i]
				break

		with open(os.path.join(results_path, "kpi.txt"), "w") as f:
			f.write(f"Overshoot: {overshoot}\n")
			f.write(f"Settling Time: {settling_time}\n")
			f.write(f"Steady State Error: {steady_state}\n")

		print(f"Results successfully saved in: {os.path.abspath(results_path)}")

		pygame.quit()


		# End of user custom code region. Please don't edit beyond this point.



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
                      
	visualizer = Visualizer(args)
	visualizer.mainThread()


if __name__ == '__main__':
	main()