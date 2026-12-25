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
;; robot stepped, in 12 rises of 48 with a light hand on it (none now). Back on its back on the way, it begins anew.
(defmove floor-exit []
  (let [;; still under its speed (m/s); a goal reached within tol deg; a joint's speed up in ramp and in to its goal over
        ;; arrive (s); a joint that yields told less of its rate from this share of its drive's torque
        still 0.03 tol 2.0 ramp 0.22 arrive 0.10 yields 0.3
        ;; its chest faces up (deg, 90 on its back): less than sided on its side, than leant over past that, than turned
        ;; toward its front, than prone flat on it; more than undone on its side again, than askew not on hands and knees,
        ;; than supine on its back; its left side faces up or down more than topmost on its side; its head up less than flat
        ;; it lies; its lower shoulder no farther forward than behind, that arm behind it
        sided 30.0 leant -25.0 turned -40.0 prone -50.0 undone -5.0 askew -30.0 supine 40.0 topmost 45.0 flat 25.0 behind 10.0
        ;; its capture point back within this of its soles' middle (m); its ankles' gain on it (deg/s a m) and range (deg)
        poised 0.06 poise-gain 1000.0 ankle-lo -48.0 ankle-hi 30.0
        ;; its ankles' stop, its toes tucked; its arms over its head
        tucked -46.0 overhead 168.0]
    (:constants (:still still :tol tol :ramp ramp :arrive arrive :yield-from yields :sided sided :on-front turned
                 :on-back supine :fallen -200.0 :flat flat :behind behind :topmost topmost :poised poised
                 :poise-gain poise-gain :ankle-lo ankle-lo :ankle-hi ankle-hi)
     :holds true
     :phases [(:name :recline :ends :level :next :tuck :within 6.0
               :goals (:elbow [120.0 60.0] :shoulder [-72.0 30.0] :hip [-104.0 25.0] :knee [128.0 60.0]
                       :spine [4.0 40.0] :neck [35.0 60.0]))
              (:name :tuck :yields true :ends :stilled :next :push :turns :wing :on-front prone :leant leant :within 8.0
               :near (:shoulder [-26.0 150.0])
               :far (:shoulder [overhead 220.0])
               :goals (:hip [-54.0 150.0] :knee [146.0 170.0] :ankle [-12.0 90.0] :hip-roll [0.0 60.0]
                       :hip-yaw [0.0 60.0] :ankle-roll [0.0 60.0] :elbow [13.0 120.0] :shoulder-roll [2.0 60.0]
                       :spine [-12.0 60.0] :spine-roll [0.0 40.0] :waist [0.0 60.0] :neck [10.0 50.0]
                       :head [0.0 60.0]))
              (:name :push :yields true :ends :sided :next :over :within 14.0
               :near (:hip [0.0 120.0] :knee [110.0 90.0] :hip-roll [20.0 80.0] :shoulder [110.0 170.0]
                      :elbow [10.0 90.0] :shoulder-roll [-20.0 60.0])
               :far (:hip [-60.0 60.0] :knee [112.0 90.0] :hip-roll [0.0 40.0] :shoulder [overhead 150.0]
                     :elbow [10.0 60.0] :shoulder-roll [6.0 40.0])
               :goals (:ankle [0.0 60.0] :hip-yaw [0.0 30.0] :spine [0.0 40.0] :spine-roll [0.0 30.0]
                       :waist [-30.0 60.0] :neck [16.0 50.0] :head [-30.0 60.0]))
              (:name :over :yields true :ends :stilled :next :lay :turns :lay :within 10.0
               :near (:hip [-70.0 120.0] :knee [60.0 100.0] :hip-roll [-10.0 40.0] :shoulder [130.0 90.0]
                      :shoulder-roll [0.0 60.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0])
               :goals (:waist [0.0 60.0] :neck [-6.0 40.0]))
              (:name :reach :yields true :falls :tuck :ends :stilled :next :pull :turns :lay :within 10.0
               :near (:hip [-85.0 120.0] :knee [30.0 150.0] :hip-roll [-10.0 40.0] :shoulder [70.0 100.0]
                      :elbow [10.0 200.0] :shoulder-roll [0.0 60.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0])
               :goals (:waist [0.0 60.0] :neck [10.0 40.0]))
              (:name :pull :yields true :falls :tuck :ends :stilled :next :tuck :swaps true :turns :lay :within 10.0
               :near (:hip [-30.0 120.0] :knee [120.0 170.0] :hip-roll [-10.0 40.0] :shoulder [90.0 100.0]
                      :elbow [100.0 200.0])
               :far (:hip [0.0 80.0] :knee [10.0 140.0] :shoulder [172.0 90.0]))
              (:name :lay :yields true :falls :reach :on-back undone :ends :stilled :next :gather :within 4.0
               :goals (:hip [-6.0 70.0] :knee [14.0 60.0] :hip-roll [6.0 40.0] :shoulder [150.0 60.0]
                       :elbow [10.0 60.0] :shoulder-roll [10.0 40.0] :spine [0.0 40.0] :waist [0.0 60.0]
                       :neck [-14.0 40.0] :head [0.0 60.0]))
              (:name :wing :yields true :falls :tuck :on-back undone :ends :stilled :next :press :within 8.0
               :goals (:elbow [150.0 200.0] :shoulder [-60.0 150.0] :shoulder-roll [12.0 60.0] :hip [-6.0 80.0]
                       :knee [14.0 80.0] :hip-roll [12.0 40.0] :hip-yaw [0.0 40.0] :ankle [-40.0 90.0]
                       :ankle-roll [0.0 40.0] :spine [0.0 40.0] :spine-roll [0.0 40.0] :waist [0.0 60.0]
                       :neck [-20.0 40.0] :head [0.0 60.0]))
              (:name :press :falls :tuck :on-back askew :ends :reached :next :draw :within 10.0
               :goals (:elbow [10.0 90.0] :shoulder [90.0 100.0] :shoulder-roll [30.0 60.0] :hip [-70.0 60.0]
                       :hip-roll [24.0 90.0] :knee [80.0 70.0] :ankle [tucked 60.0]))
              (:name :gather :falls :reach :on-back askew :ends :reached :next :draw :within 10.0
               :goals (:hip [-60.0 80.0] :hip-roll [24.0 90.0] :knee [70.0 100.0] :ankle [-40.0 90.0]
                       :shoulder [150.0 40.0] :elbow [10.0 60.0] :neck [-20.0 40.0]))
              (:name :draw :falls :tuck :on-back askew :ends :reached :next :back :within 10.0
               :goals (:hip [-116.0 80.0] :hip-roll [18.0 90.0] :knee [134.0 90.0] :ankle [tucked 40.0]
                       :shoulder [128.0 40.0] :elbow [4.0 60.0]))
              (:name :back :falls :tuck :ends :reached :next :rock :within 8.0
               :goals (:hip [-124.0 40.0] :hip-roll [12.0 90.0] :knee [148.0 50.0] :shoulder [120.0 40.0]
                       :elbow [0.0 60.0] :spine [30.0 40.0]))
              (:name :rock :falls :tuck :ends :poised :next :rise :within 6.0
               :goals (:hip [-124.0 40.0] :hip-roll [12.0 90.0] :shoulder [50.0 60.0] :elbow [-4.0 60.0]
                       :spine [44.0 40.0] :neck [-20.0 40.0]))
              (:name :rise :falls :tuck :ends :reached :next :done :within 6.0
               :goals (:knee [122.0 60.0] :ankle [-0.03 120.0 :poise] :hip [-94.0 58.0] :hip-roll [4.0 90.0]
                       :shoulder [60.0 40.0] :spine [32.0 24.0] :neck [-8.0 30.0]))
              (:name :done :ends :reached :next :done)])))
