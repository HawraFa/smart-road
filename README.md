# Smart Road

A simple Rust-based traffic simulation using SDL2 for rendering and user interaction. The project simulates autonomous vehicles moving through a controlled intersection using a custom traffic management strategy without traditional traffic lights.

## Overview

This project simulates vehicles navigating a cross intersection with smart control logic to avoid collisions, manage traffic flow, and collect runtime statistics.

It is based on a traffic management system where autonomous vehicles (AVs) follow fixed routes through an intersection and must obey safety constraints.

## Features

- Cross-intersection traffic simulation
- Autonomous vehicle movement logic
- Multiple velocity levels per vehicle
- Safety distance collision prevention
- Real-time rendering using SDL2
- Vehicle animation with directional movement
- Random vehicle generation via keyboard input
- Continuous spawn mode
- Simulation statistics after exit

## Requirements

- Rust (2021 edition)
- SDL2 development libraries

## How to Build and Run

Install Rust:
https://www.rust-lang.org/

Install SDL2 for your operating system.

Then run:

cargo run

## Controls

- Arrow Up: spawn vehicle from south to north  
- Arrow Down: spawn vehicle from north to south  
- Arrow Left: spawn vehicle from east to west  
- Arrow Right: spawn vehicle from west to east  
- R: continuously generate random vehicles  
- Esc: end simulation and show statistics  

## System Rules

- Vehicles follow fixed lane directions and cannot change routes  
- Each vehicle has at least 3 velocity levels  
- Safety distance must always be respected  
- Physics-based movement is implemented using:
  - velocity = distance / time  

## Vehicle Properties

Each vehicle includes:

- time: time taken to cross the intersection  
- distance: distance traveled through the system  
- velocity: current speed of the vehicle  

## Statistics Displayed

After simulation ends:

- Maximum number of vehicles that passed the intersection  
- Maximum recorded velocity  
- Minimum recorded velocity  
- Maximum time taken to cross  
- Minimum time taken to cross  
- Number of close calls (safety distance violations)

## Configuration Notes

- Vehicles must not spawn on top of each other when keys are spamming  
- Continuous spawning must be controlled through the game loop  
- Vehicles must animate correctly when turning (direction-aware rendering required)

## Project Goal

The goal is to design a collision-free, congestion-aware intersection management system for autonomous vehicles, simulating realistic traffic flow without traffic lights.

## Contributors

Hawra Fadhel  
Khaireya Alhayki
