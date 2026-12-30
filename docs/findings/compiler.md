# Findings: the robot's law compiled

The robot's numpy compiled to C and held bit for bit (`tools.cores.trace`,
`emit`, `held`, `bodied`): numpy's own orders, the parts compiled, what they
cost in time and in memory. The board's findings: [FINDINGS](../FINDINGS.md).

- The robot's numpy compiled to C (`tools.cores.trace`, `emit`, `held`): traced
  on the robot's own arrays, each statement a loop nest at the layout, each
  einsum summed in the order numpy's own result shows (the regressor's
  'nij,nj->ni' SSE's two lanes, the other 222 a plain sum), held bit for bit on
  the arrays traced and on fresh ones. One state's program at one state over any
  number: the regressor 0 of 5.35 M entries apart, the C 5.95 ms at -O3 for 400
  states (8.0 at -O2, 8.5 at -O1, each level bit for bit), gcc 18 s and 0.79 GB.
  Built in the walking process the trace held the robot's world 0.88 s: built in
  a process apart, numpy's own meanwhile, kept by what the C is made of.
- The robot's sensing compiled on the body (`tools.cores.bodied`): `wbc.sense`
  traced on a twin of the body, the data's arrays and the scratch externs, each
  MuJoCo call mujoco.dll's by the prototype in mujoco.h, each matmul numpy's
  BLAS through `wbc_matmul`. 130 -> 32 us a call, 0 of 40 configurations apart;
  the robot's walk 765 -> 713 us a pass, the two in one process pass by pass,
  the trajectory the same to the bit over 6000 passes. Traced and written 10 ms
  at the first pass of the robot's law, built 0.9 s in a thread, held on the
  twin 4.5 ms; a new library's first load 40 ms, loaded in the thread. The
  robot's step pointed at the block in one write, the 24 pointers from the
  block's base (`step.POINTED`): the step's call 142 -> 98 us, the Python 92 ->
  47.
- numpy 2.5's reductions, read off the bits: a sum from +0.0 (`np.sum([-0.0])`
  is 0.0), a run innermost in memory and summed pairwise - eight running sums
  from 8 terms, halves past 128 -, an axis not innermost added in order; min and
  max from the first in order; a mean the sum over the count. numpy's maximum
  and minimum keep the second operand at a tie of zeros at every length (maxpd,
  minpd), Python's max and min the first, numpy's clip x; `wbc_np.h`'s `npmax`
  and `npmin` Python's, `npmaximum` and `npminimum` numpy's. Compiled, 38
  statements of them bit for bit (`test_compiled`).
- The functions of the robot's law compiled on their own memory
  (`bodied.on_args`): each array given an extern in the array's own memory -
  `grip.felt`'s `seen` and `situation.gripped`'s `out` written where Python
  writes them -, a dict's entry rebound written back, a number traced, the rest
  pinned; an einsum over two summed indices numpy's (`kjab,kjb->ka`: j outer,
  each run over b in SSE's two lanes, 500 of 500 draws). `grip.felt` 51 -> 16 us
  a call; the robot's walk 797 -> 696 us a pass with the sensing, felt, gripped
  and the step's pointers, the two in one process pass by pass, the trajectory
  the same to the bit.
- The robot's estimate, grip floor and situation compiled beside the earlier
  parts (`compiled.laid`): `np.array` of scalars laid as numpy does, a product
  along an axis from one in turn; `estimate.step`'s and `grip.outside`'s Python
  max and float numpy's, the same bits. The robot's walk 780 -> 648 us a pass
  with the seven, p99 2.32 -> 1.76 ms, the two in one process pass by pass, the
  trajectory the same to the bit.
- The arithmetic of the robot's ask a function apart, compiled (`postures.poses`;
  `given` the ask from the poses by the robot's stance). A compiled call 16 ->
  6.75 us: an argument the same array as the last call's keeps the address, one
  converted written into a dedicated buffer, an address read off numpy's array
  head. The robot's drives' step pointed only at the law's new arrays (the
  median pass 251 -> 198 us); `borne.read` over the pushed segments alone. The
  robot's walk 792 -> 600 us a pass, p99 2.26 -> 1.49 ms, the two in one process
  pass by pass, the trajectory the same to the bit.
- The robot's sensing flat compiled (`modal.sensed`): a dict argument lazy - an
  entry an extern when the code reads the entry, the presence pinned -, a float
  in the dict traced; one another part's last result addressed off that part's
  block in one write, 19 of the robot's 24 sensed arrays (`sources`); an output
  that is a whole argument handed back as the caller's own array, as Python
  does. 21 -> 10.6 us a call; `wbc.pointer` an address read off the array's
  head. The robot's walk 773 -> 576 us a pass, p99 2.25 -> 1.42 ms, the two in
  one process pass by pass, the trajectory the same to the bit.
- The regressor's two einsums of no element (`nhi,nic->nhc`, h of 0) took no
  order in C and shifted every later one by two; once an order carried the
  einsum's letters the build apart died on the order, the robot's wear window
  ran numpy's regressor (parts 27 -> 54 ms) and `test_sysid` held numpy to
  numpy. Each einsum holds a separate order now; numpy's orders read off random
  states - the robot's rest pose twice read SSE's lanes as a plain sum -; a
  build apart keeps the error raised as the refusal; the test holds that the C
  was built. The robot's compiled parts traced and held 5 ms apart: the first
  pass 47.6 -> 11.1 ms, none past 20. A ctypes field's view in numpy's own dtype
  (`wbc.plain`): as_array's equal one made numpy copy the step's arrays at each
  `ascontiguousarray`, the robot's drives re-pointed each pass (29 -> 23 us a
  pass).
- `check_contacts`' arithmetic a function apart, compiled (`touch.soles`, now
  the python reference's beside `wbc_touch.c`): each sole's pushes and their
  sizes as numpy's 1-d norms, the toes' lowest tip, the floor under the tip;
  `check_contacts` keeps the robot's state, the branch and Python's hypot. The
  robot's walk 710 -> 491 us a pass with ten parts, p99 2.17 -> 1.32 ms, the two
  in one process pass by pass, the trajectory the same to the bit.
- The step's struct held a numpy self-view (`np.frombuffer(k)` on k): an ndarray
  is not the collector's, so struct, view and the compiled part of the robot's
  sensing with the twin and builds were never freed - 34 MB a session,
  `test_scenarios` out of memory at 522 s. The view lies in the step's views. A
  twin (16.4 MB, the MjData's arena 15.7) let go once the twin's part is held: a
  session 84 -> 34-52 MB before the collector, numpy's own 34.
- A compiler's change leaves every kept build cold: under a relay of eight,
  each suite with the robot's wear window began a regressor build apart
  (1.5 GB) - 17 in two minutes, five in one second - outside the relay's gate,
  and the laptop's commit ran out (`test_scenarios` and VS Code down). A build
  apart begins through `bookings.admitted` (the ledger's room) and one a build
  machine-wide (the build's marker); gcc one a library machine-wide
  (`build_claimed.claimed`, the others waiting) and one at a time a process. The same
  run after: free commit 5.14 GB at the lowest.
- The tracer's rules for the numpy of the robot's kernel (trace.py, trace_np.py,
  emit.py, bodied.on_shapes), each held in test_compiled: numpy 2.5's `**` on a
  float array takes square at 2, reciprocal at -1, sqrt at 0.5 and np.power
  else, the power loop special-casing a stride-0 exponent; the generated C and
  numpy reach the same UCRT pow (4 million draws, none apart); np.linalg.solve
  and inv on wbc_solve and wbc_inv, a singular matrix numpy's LinAlgError; at
  matrix @ matrix numpy 2.5 copies an operand BLAS cannot take and calls gemm.
