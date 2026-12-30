;; =============================================================================
;; FILE: bed_entry.lisp
;; DOMAIN: The robot's Way into a Bed over Its End: Down on Its Hands, Its Knees Up, Wriggled to the Middle
;; =============================================================================
(defpackage :ortho-dsp.bed-entry
  (:use :ortho-dsp.core)
  (:export #:bed-entry))
(in-package :ortho-dsp.bed-entry)

;; The robot's way into a bed over its end to its middle, a move whose phases end by what the robot senses
;; (machine.moves.sensed, wbc_sensed.c; moves.lisp's words), none by the clock, played by the robot's text's recline
;; (`:joint-program`, bed_lean.lisp), its text going on under it. A mattress gives, so the robot need not set itself
;; down on it as on a floor: it lands on what it has nearest, one part after the other, and lets the foam take each.
;; Pulled 0.34 m in on its arms and legs (`:pull`) its hips open and its arms reach back; caught on its hands (`:tip`)
;; its elbows fold under it, its elbows and shoulder blades down (`:down`); past its balance its knees come up as its
;; trunk's counterweight (`:back`). Laid back straight, legs out, its head came down at 2.3 m/s and its legs stood in
;; the air. Then it wriggles up the bed as a larva does, a wave from its feet to its head and the sides in turn
;; (`:near`, `:far`): its feet come in under its knees one after the other, its pelvis comes up on both, they push it
;; up the bed on its shoulders and its head, its trunk bending to and fro, and it sinks as the near foot steps in
;; while the far one still pushes. The mattress rubs every part alike, 0.6 at rest and 0.45 once it slides, so what
;; bears less slides first: the push opens its knees only as fast as its feet bear, none at grip-lo of it and whole at
;; grip-hi, and is over where they hold them back and the robot is still (`:grips`) - opened at their rate whatever
;; they bore, the first push slid its feet 21 cm back off the bed's end and it never came up it; over at the first dip
;; of what they bore, it ended on the foam's bounce. The robot rocks over and lets its legs down only at the middle
;; (`:short`), and else pushes again. The robot's arms work with its legs: as its feet come in its elbows go out
;; aside, spread; as it lifts it digs them into the foam, and pushes once its pelvis is up; as it pushes it draws them
;; in to its sides, its upper back borne off what drags. They push it more than its feet do, so its feet need bear
;; less of it. With its arms lying by its sides a wave went 6 to 8 cm on its blades, ten to the middle; so it goes 22,
;; three. As it pushes its pelvis shifts sideways over its feet toward the bed's middle (`:shifts`): laid 8 cm aside
;; it ends within 8, askew by 5 deg within 8 - left to itself 12 and 15. One side leading the push turned it 10-20 deg
;; a wave, and led by one side again and again it turned no way back and rolled onto its arm, which bore a third of
;; it: 6-13 cm a wave for 20-24. At the middle its knees rock over to one side, less to the other, and its legs are
;; let down one after the other. The joints' speeds are carried from phase to phase, up to their rates in ramp and in
;; to their goals over arrive, a phase over once within its deg of them. The robot's legs are lifted with its knees
;; folded: told straight they stood 60-80 deg up in the air; its hips open toward its lie at the pull's own pace: told
;; the puppet's -75 deg off a bed 0.50 m up, where it sits -69, it stood up off it and fell.
(defmove bed-entry []
  (let [;; the robot's feet's share of its weight planted; its pelvis pulled in from the bed's end (m); still under its
        ;; speed (m/s); lying past its pitch (deg); at the middle once this near it (m), the strokes at most, a stroke
        ;; over this short of it (m); a goal reached within tol deg
        plant 0.05 pull-in 0.34 still 0.02 lain -78.0 near 0.05 strokes 14.0 short 0.05 tol 2.0
        ;; caught by its hands' share, or leant back past them; tipped past its balance (deg)
        catch 0.12 leant -45.0 tipped -72.0
        ;; the shares its feet bear of it that its knees go from and at their rate
        grip-lo 0.32 grip-hi 0.47
        ;; its hips' turn over its feet a metre it lies aside of the middle (deg)
        home 200.0
        ;; a joint's speed up in ramp and in to its goal over arrive (s)
        ramp 0.22 arrive 0.10
        ;; its trunk's bend and turn to the near side in the wave, its head's, its hips' stance
        bend 5.0 twist 4.0 nod 14.0 apart 8.0
        ;; its arms by its sides, sunk to the foam
        beside -8.0 eased 12.0 out 20.0
        ;; and at work: its elbows aside, bent and hardly on the foam, dug into it, and drawn in to its sides
        spread 50.0 bent 85.0 light -4.0 dig -36.0 drawn 12.0]
    (:constants (:plant plant :pull-in pull-in :still still :lain lain :strokes strokes :short short :tol tol
                 :catch catch :leant leant :tipped tipped :grip-lo grip-lo :grip-hi grip-hi
                 :home home :ramp ramp :arrive arrive)
     :holds false
     :phases [(:name :feet :ends :feet :goals (:knee [95.0 20.0] :ankle [0.0 30.0]))
              (:name :pull :ends :pulled :within 4.0
               :goals (:shoulder [30.0 90.0] :elbow [0.0 40.0] :hip [-40.0 40.0] :knee [45.0 100.0] :ankle [0.0 46.0]
                       :neck [20.0 50.0]))
              (:name :tip :ends :hands
               :near (:shoulder [-52.0 160.0] :elbow [16.0 90.0] :shoulder-roll [22.0 80.0])
               :far (:shoulder [-50.0 150.0] :elbow [18.0 90.0] :shoulder-roll [20.0 70.0])
               :goals (:hip [-8.0 80.0] :knee [52.0 60.0] :ankle [-10.0 40.0] :spine [10.0 40.0] :neck [24.0 60.0]))
              (:name :down :ends :tipped
               :near (:shoulder [-34.0 60.0] :elbow [84.0 110.0]) :far (:shoulder [-32.0 60.0] :elbow [82.0 104.0])
               :goals (:hip [-8.0 80.0] :knee [52.0 60.0] :spine [14.0 40.0] :neck [26.0 60.0]))
              (:name :back :ends :lying :within 360.0
               :near (:hip [-84.0 85.0] :knee [108.0 85.0]) :far (:hip [-72.0 60.0] :knee [92.0 60.0])
               :goals (:ankle [-14.0 40.0] :spine [16.0 30.0] :neck [26.0 40.0] :shoulder [-14.0 70.0]
                       :elbow [40.0 80.0] :shoulder-roll [24.0 40.0]))
              (:name :draw :ends :reached :within 14.0
               :near (:hip [-60.0 110.0] :knee [146.0 130.0] :ankle [-20.0 80.0])
               :far (:hip [-64.0 90.0] :knee [134.0 100.0] :ankle [-10.0 60.0])
               :goals (:hip-roll [apart 40.0] :hip-yaw [0.0 40.0] :shoulder [beside 40.0] :elbow [eased 50.0]
                       :shoulder-roll [out 40.0] :spine [6.0 40.0] :neck [12.0 40.0] :spine-roll [(- bend) 40.0]
                       :waist [(- twist) 40.0]))
              (:name :step :ends :reached :within 12.0
               :near (:hip [-50.0 60.0] :knee [142.0 60.0] :ankle [-34.0 90.0])
               :far (:hip [-58.0 110.0] :knee [146.0 120.0] :ankle [-26.0 90.0])
               :goals (:spine [0.0 40.0] :neck [6.0 40.0] :spine-roll [bend 40.0] :waist [twist 40.0] :head [nod 50.0]
                       :shoulder [light 80.0] :elbow [bent 90.0] :shoulder-roll [spread 90.0]))
              (:name :in-near :ends :reached :from (:knee [0.0 115.0]) :within 18.0
               :near (:hip [-62.0 120.0] :knee [146.0 150.0] :ankle [-12.0 90.0])
               :far (:hip [-14.0 60.0] :knee [90.0 30.0] :ankle [-20.0 40.0])
               :goals (:spine [4.0 40.0] :spine-roll [bend 40.0] :waist [twist 40.0] :shoulder [light 80.0]
                       :elbow [bent 90.0] :shoulder-roll [spread 90.0]))
              (:name :in-far :ends :reached :from (:knee-near [120.0 180.0] :knee-far [0.0 115.0]) :swaps true
               :within 14.0
               :near (:hip [-48.0 80.0] :knee [142.0 60.0] :ankle [-34.0 80.0])
               :far (:hip [-60.0 120.0] :knee [146.0 150.0] :ankle [-20.0 90.0])
               :goals (:spine-roll [(- bend) 40.0] :waist [(- twist) 40.0] :head [(- nod) 60.0] :shoulder [light 80.0]
                       :elbow [bent 90.0] :shoulder-roll [spread 90.0]))
              (:name :lift :ends :reached :from (:knee [116.0 180.0]) :within 10.0
               :goals (:hip [-2.0 86.0] :knee [135.0 50.0] :ankle [-35.0 90.0] :spine [-4.0 30.0] :neck [4.0 30.0]
                       :shoulder [dig 80.0] :elbow [bent 90.0] :shoulder-roll [spread 90.0]))
              (:name :push :ends :middle :counts true :grips true :shifts true :within 8.0
               :goals (:hip [1.0 50.0] :knee [86.0 62.0] :ankle [-24.0 50.0] :hip-roll [apart 40.0]
                       :spine-roll [(- bend) 30.0] :waist [(- twist) 30.0] :head [(- nod) 40.0]
                       :shoulder [dig 60.0] :elbow [bent 60.0] :shoulder-roll [drawn 40.0]))
              (:name :rock :ends :reached :from (:short [-9.0 near]) :swaps true :within 9.0
               :near (:hip [-44.0 60.0] :knee [104.0 60.0] :hip-roll [20.0 50.0] :hip-yaw [6.0 40.0])
               :far (:hip [-40.0 60.0] :knee [98.0 60.0] :hip-roll [-4.0 50.0] :hip-yaw [-6.0 40.0])
               :goals (:ankle [-15.0 40.0] :spine [2.0 30.0] :neck [6.0 30.0] :spine-roll [(- bend) 30.0]
                       :waist [-10.0 40.0] :head [nod 40.0] :shoulder [beside 60.0] :elbow [eased 90.0]
                       :shoulder-roll [out 60.0]))
              (:name :rock-back :ends :reached :from (:short [-9.0 near] :hip [-90.0 -15.0]) :within 9.0
               :near (:hip [-38.0 45.0] :knee [90.0 45.0] :hip-roll [15.0 40.0] :hip-yaw [4.0 30.0])
               :far (:hip [-30.0 45.0] :knee [66.0 55.0] :hip-roll [1.0 40.0] :hip-yaw [-4.0 30.0])
               :goals (:spine-roll [-3.0 24.0] :waist [-6.0 30.0] :head [8.0 30.0]))
              (:name :let-down :ends :reached :from (:short [-9.0 near] :hip [-90.0 -10.0]) :within 9.0
               :near (:hip [-22.0 45.0] :knee [50.0 55.0]) :far (:hip [-9.0 45.0] :knee [16.0 60.0])
               :goals (:hip-roll [6.0 25.0] :hip-yaw [5.0 25.0] :spine [0.0 30.0] :neck [2.0 30.0]
                       :spine-roll [2.0 14.0] :waist [2.0 14.0] :head [11.0 24.0] :shoulder [beside 20.0]
                       :elbow [10.0 20.0] :shoulder-roll [15.0 20.0]))
              (:name :straight :ends :stilled :from (:knee [-5.0 72.0]) :within 2.5
               :near (:hip [-6.0 36.0] :knee [14.0 48.0]) :far (:hip [-4.0 30.0] :knee [8.0 30.0])
               :goals (:ankle [-18.0 20.0] :spine-roll [0.0 10.0] :waist [0.0 10.0] :head [nod 20.0]))
              (:name :done :ends :reached :from (:knee [-5.0 40.0]))])))
