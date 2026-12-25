;; =============================================================================
;; FILE: floor_exit.lisp
;; DOMAIN: The robot's Way up off the Floor: Turned onto Its Front, up on Its Knees and Hands, Rocked Back onto Its Soles
;; =============================================================================
(defpackage :ortho-dsp.floor-exit
  (:use :ortho-dsp.core)
  (:export #:floor-exit))
(in-package :ortho-dsp.floor-exit)

;; The robot's way up off the floor, however it lies on it, to a crouch its law stands up from (motion.lisp's
;; rise_floor): a move whose phases end by what the robot senses (machine.moves.sensed, wbc_sensed.c; moves.lisp's
;; words), none by the clock. From its back the robot does not come over its feet: sat up between hands and heels its
;; centre of mass stands 0.28 m behind its heels, the ankles at their stop hold its toes 40 deg up, and the arms, 0.6 m,
;; leave the floor 29 deg before it is over them, 1.2 m/s short. So it turns onto its front, where every pose on the way
;; stands by itself.
;; Sat, its arms fold and let it down (`:recline`). On its back or its side it draws both knees up and lays the far arm
;; over its head (`:tuck`) - at its side that arm lay under it, bore 0.6 of it, and no push turned the robot over -; the
;; near foot presses down, its knee bent, and the near arm swings across (`:push`) - stretched instead, the leg slid the
;; robot 27 cm along the floor -; on its side its near knee falls in front and its far leg stretches (`:over`), and it
;; comes to lie flat (`:lay`). Left on its side, still, it has no swing to go over by: its near foot and hand are set out
;; on the floor ahead of it (`:reach`), and its knee and elbow, folding, pull it over them (`:pull`) - begun anew from
;; there instead, it lay on its side as a log for 8 tries. Not over by then, it tries by the other side. The side it rolls
;; over toward is the one with more room, on its side already the one it lies on: toward a wall 0.9 m from its head its
;; upper arm came down against that and held it. The knees come in under it both at once (`:gather`, `:draw`), wide. On its
;; front already, or leant toward it with its lower arm behind it (`behind`), it folds its arms back (`:wing`) and, once it
;; lies still, presses itself up on them (`:press`), its hands and knees wide: swung over its head they pass under it and
;; roll it over. Leant 34 deg past its side that lower arm, told over its head, caught under its thigh for 5 s (20 rises of
;; 24 took 12 to 18 s, all under 10 now); before it the arm goes over its head, folded back it lay under the robot. Pressed
;; up as it still rocked, or on narrow hands, it rolled off them.
;; On hands and knees with its toes tucked it folds over its heels (`:back`) and its hands push it back, its soles
;; rolling from their balls to flat (`:rock`), till its capture point comes within `poised` of their middle: pushed on,
;; it sat down backward. There its knees open while its ankles hold its capture point over its soles (`:poise`), its hips
;; and its spine along the poses that balance, to its pelvis 0.45 m up (`:rise`), flat on its soles: taken on to 0.69 m
;; so, it stood on its toes, its heels 33 deg up, and stepped back. The ankles hold that point 3 cm behind the soles'
;; middle: the robot's law, taking over, sends it 2-4 cm on, and held 2 cm ahead of the middle it passed 0.11 m and the
;; robot stepped, in 12 rises of 48 with a light hand on it (none now).
;; What each phase asks (`:from`) and keeps (`:while`) was laid from how the robot lay as each began in 125 rises that
;; went well. An arm caught across under it is drawn out first (`:free`). On its front with its arms at its sides or
;; ahead it folds them as they are (`:wing-flat`); both wings begin `:at-once`, whatever it was at. Told by each phase's
;; own next instead, a robot rolled back onto its side drew its knees in under nothing and one flat on its front lay it
;; over again: by its front it was up in 16.5 s in the median, now 8.7, and 59 of 60 lies never seen before were up.
(defmove floor-exit []
  (let [;; still under its speed (m/s); a goal reached within tol deg; a joint's speed up in ramp and in to its goal over
        ;; arrive (s); a joint that yields told less of its rate from this share of its drive's torque
        still 0.03 tol 2.0 ramp 0.22 arrive 0.10 yields 0.3
        ;; its chest faces up (deg, 90 on its back): less than sided on its side, than leant over past that, than turned
        ;; toward its front, than prone flat on it; more than undone on its side again, than askew not on hands and knees,
        ;; than supine on its back; its left side faces up or down more than topmost on its side; its head up less than flat
        ;; it lies; its lower shoulder no farther forward than behind, that arm behind it
        sided 30.0 leant -32.0 turned -40.0 prone -50.0 undone -5.0 askew -30.0 supine 40.0 topmost 45.0 flat 25.0 behind 10.0
        ;; its capture point back within this of its soles' middle (m); its ankles' gain on it (deg/s a m) and range (deg)
        poised 0.06 poise-gain 1000.0 ankle-lo -48.0 ankle-hi 30.0
        ;; its ankles' stop, its toes tucked; its arms over its head
        tucked -46.0 overhead 168.0]
    (:constants (:still still :tol tol :ramp ramp :arrive arrive :yield-from yields :sided sided :flat flat
                 :topmost topmost :poised poised
                 :poise-gain poise-gain :ankle-lo ankle-lo :ankle-hi ankle-hi)
     :holds true
     :phases [(:name :recline :ends :level :within 6.0
               :goals (:elbow [120.0 60.0] :shoulder [-72.0 30.0] :hip [-104.0 25.0] :knee [128.0 60.0]
                       :spine [4.0 40.0] :neck [35.0 60.0]))
              (:name :tuck :yields true :ends :stilled :from (:up [-90.0 flat]) :within 8.0
               :near (:shoulder [-26.0 150.0])
               :far (:shoulder [overhead 220.0])
               :goals (:hip [-54.0 150.0] :knee [146.0 170.0] :ankle [-12.0 90.0] :hip-roll [0.0 60.0]
                       :hip-yaw [0.0 60.0] :ankle-roll [0.0 60.0] :elbow [13.0 120.0] :shoulder-roll [2.0 60.0]
                       :spine [-12.0 60.0] :spine-roll [0.0 40.0] :waist [0.0 60.0] :neck [10.0 50.0]
                       :head [0.0 60.0]))
              (:name :push :yields true :ends :sided
               :from (:chest [sided 90.0] :shoulder-far [110.0 200.0] :knee-near [100.0 180.0]) :within 14.0
               :near (:hip [0.0 120.0] :knee [110.0 90.0] :hip-roll [20.0 80.0] :shoulder [110.0 170.0]
                      :elbow [10.0 90.0] :shoulder-roll [-20.0 60.0])
               :far (:hip [-60.0 60.0] :knee [112.0 90.0] :hip-roll [0.0 40.0] :shoulder [overhead 150.0]
                     :elbow [10.0 60.0] :shoulder-roll [6.0 40.0])
               :goals (:ankle [0.0 60.0] :hip-yaw [0.0 30.0] :spine [0.0 40.0] :spine-roll [0.0 30.0]
                       :waist [-30.0 60.0] :neck [16.0 50.0] :head [-30.0 60.0]))
              (:name :over :yields true :ends :stilled :from (:knee [86.0 180.0]) :while (:chest [turned 90.0])
               :within 10.0
               :near (:hip [-70.0 120.0] :knee [60.0 100.0] :hip-roll [-10.0 40.0] :shoulder [130.0 90.0]
                      :shoulder-roll [0.0 60.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0])
               :goals (:waist [0.0 60.0] :neck [-6.0 40.0]))
              (:name :reach :yields true :ends :stilled
               :from (:chest [undone 90.0] :shoulder-near [100.0 200.0] :knee [-5.0 84.0])
               :while (:chest [turned supine]) :within 10.0
               :near (:hip [-85.0 120.0] :knee [30.0 150.0] :hip-roll [-10.0 40.0] :shoulder [70.0 100.0]
                      :elbow [10.0 200.0] :shoulder-roll [0.0 60.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0])
               :goals (:waist [0.0 60.0] :neck [10.0 40.0]))
              (:name :pull :yields true :ends :stilled :from (:shoulder-near [40.0 98.0] :elbow-near [-5.0 45.0])
               :while (:chest [turned supine]) :swaps true :within 10.0
               :near (:hip [-30.0 120.0] :knee [120.0 170.0] :hip-roll [-10.0 40.0] :shoulder [90.0 100.0]
                      :elbow [100.0 200.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0]))
              (:name :free :ends :reached
               :from (:chest [-180.0 supine] :shoulder-near [-28.0 90.0] :shoulder-roll-near [-90.0 -10.0]) :within 8.0
               :near (:shoulder [-36.0 60.0] :shoulder-roll [26.0 70.0] :elbow [30.0 90.0]))
              (:name :wing :yields true :ends :stilled :from (:chest [-180.0 leant] :shoulder-far [-200.0 behind])
               :while (:chest [-180.0 undone]) :at-once true :within 8.0
               :goals (:elbow [150.0 200.0] :shoulder [-60.0 150.0] :shoulder-roll [12.0 60.0] :hip [-6.0 80.0]
                       :knee [14.0 80.0] :hip-roll [12.0 40.0] :hip-yaw [0.0 40.0] :ankle [-40.0 90.0]
                       :ankle-roll [0.0 40.0] :spine [0.0 40.0] :spine-roll [0.0 40.0] :waist [0.0 60.0]
                       :neck [-20.0 40.0] :head [0.0 60.0]))
              (:name :wing-flat :yields true :ends :stilled
               :from (:chest [-180.0 prone] :shoulder-near [-200.0 100.0] :shoulder-far [behind 100.0])
               :while (:chest [-180.0 undone]) :at-once true :within 8.0
               :goals (:elbow [150.0 200.0] :shoulder [-60.0 150.0] :shoulder-roll [12.0 60.0] :hip [-6.0 80.0]
                       :knee [14.0 80.0] :hip-roll [12.0 40.0] :hip-yaw [0.0 40.0] :ankle [-40.0 90.0]
                       :ankle-roll [0.0 40.0] :spine [0.0 40.0] :spine-roll [0.0 40.0] :waist [0.0 60.0]
                       :neck [-20.0 40.0] :head [0.0 60.0]))
              (:name :press :ends :reached :from (:elbow [110.0 170.0] :shoulder [-95.0 40.0])
               :while (:chest [-180.0 askew]) :within 10.0
               :goals (:elbow [10.0 90.0] :shoulder [90.0 100.0] :shoulder-roll [30.0 60.0] :hip [-70.0 60.0]
                       :hip-roll [24.0 90.0] :knee [80.0 70.0] :ankle [tucked 60.0]))
              (:name :lay :yields true :ends :stilled
               :from (:shoulder-far [100.0 200.0] :shoulder-roll-near [-10.0 95.0]) :while (:chest [-180.0 undone])
               :within 4.0
               :goals (:hip [-6.0 70.0] :knee [14.0 60.0] :hip-roll [6.0 40.0] :shoulder [150.0 60.0]
                       :elbow [10.0 60.0] :shoulder-roll [10.0 40.0] :spine [0.0 40.0] :waist [0.0 60.0]
                       :neck [-14.0 40.0] :head [0.0 60.0]))
              (:name :gather :ends :reached :from (:chest [-180.0 -60.0] :shoulder [110.0 200.0])
               :while (:chest [-180.0 askew]) :within 10.0
               :goals (:hip [-60.0 80.0] :hip-roll [24.0 90.0] :knee [70.0 100.0] :ankle [-40.0 90.0]
                       :shoulder [150.0 40.0] :elbow [10.0 60.0] :neck [-20.0 40.0]))
              (:name :draw :ends :reached :from (:hip [-95.0 -38.0] :knee [45.0 110.0]) :while (:chest [-180.0 askew])
               :within 10.0
               :goals (:hip [-116.0 80.0] :hip-roll [18.0 90.0] :knee [134.0 90.0] :ankle [tucked 40.0]
                       :shoulder [128.0 40.0] :elbow [4.0 60.0]))
              (:name :back :ends :reached :from (:chest [-180.0 -55.0] :hip [-180.0 -92.0] :knee-near [110.0 180.0])
               :while (:chest [-180.0 supine]) :within 8.0
               :goals (:hip [-124.0 40.0] :hip-roll [12.0 90.0] :knee [148.0 50.0] :shoulder [120.0 40.0]
                       :elbow [0.0 60.0] :spine [30.0 40.0]))
              (:name :rock :ends :poised
               :from (:chest [-180.0 -50.0] :hip-near [-180.0 -104.0] :knee-near [126.0 180.0] :up [5.0 90.0])
               :while (:chest [-180.0 supine]) :within 6.0
               :goals (:hip [-124.0 40.0] :hip-roll [12.0 90.0] :shoulder [50.0 60.0] :elbow [-4.0 60.0]
                       :spine [44.0 40.0] :neck [-20.0 40.0]))
              (:name :rise :ends :reached
               :from (:chest [-180.0 -20.0] :hip-near [-180.0 -104.0] :knee-near [126.0 180.0] :up [25.0 90.0])
               :while (:chest [-180.0 supine]) :within 6.0
               :goals (:knee [122.0 60.0] :ankle [-0.03 120.0 :poise] :hip [-94.0 58.0] :hip-roll [4.0 90.0]
                       :shoulder [60.0 40.0] :spine [32.0 24.0] :neck [-8.0 30.0]))
              (:name :done :ends :reached :from (:up [40.0 90.0]))])))
