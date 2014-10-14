# sawConstraintController and Constrainted Optimization

## Overview

The sawConstraintController package is used to calculate the desired motion of a robot at a specific point in time given one or many ideal motions and a series of constraints on this motion. A series of linear equations is constructed that represents these terms, and a least squares solver is used to acquire the ``best'' motion of the robot in question. This page first explains the format of these equations, how to convert a given constraint into the necessary form, and then how to use the VFController class (or a subclass) to enact the constraints.

This page is a work in progress. The descriptions and examples shown below were adapted from a DVRK implementation.