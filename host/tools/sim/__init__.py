"""The firmware's drive core on this host: the observer run, the Monte Carlo."""

#: The most one scenario's run may take on the relay, s; how far a run laid again starts turned, rad.
RUN_S, WOBBLE_RAD = 900.0, 2e-4
#: A search's candidates split over the batons, each shard a file of its run's own folder.
SHARD = 'shard_%d.json'
