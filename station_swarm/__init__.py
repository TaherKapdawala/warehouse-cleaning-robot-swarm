"""Dirt-driven specialist cleaning swarm for a Japanese station concourse.

The package is split so the swarm logic can be tested without a GPU:

* ``config``   - robot roles, mess types and the light / balanced / ultra presets
* ``layout``   - station concourse geometry shared by the simulator and renderer
* ``navgrid``  - occupancy grids and cached distance fields used for routing
* ``sim``      - the swarm itself: messes, crowds, detection, auctions, failures
* ``isaac_*``  - Isaac Sim 6.2 scene building and live visualisation (needs Kit)
"""
