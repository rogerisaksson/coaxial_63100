"""The firmware's drive core on this host: the observer run, the Monte Carlo."""

#: The most one scenario's run may take on the relay, s; how far a run laid again starts turned, rad.
RUN_S, WOBBLE_RAD = 900.0, 2e-4
#: The cosine past which two ways lie along each other, and a third is taken to cross them by.
ALONG = 0.9
#: A search's candidates split over the batons, each shard a file of its run's own folder.
SHARD = 'shard_%d.json'
