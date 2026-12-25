;; =============================================================================
;; FILE: floor_sit.lisp
;; DOMAIN: The robot Sat up on the Floor from Its Back: over Its Elbows onto Its Hands, Its Heels Drawn in
;; =============================================================================
(defpackage :ortho-dsp.floor-sit
  (:use :ortho-dsp.core)
  (:export #:floor-sit))
(in-package :ortho-dsp.floor-sit)

;; The robot sat up on the floor from its back, to where its scoot begins (scoot.lisp's lean, `machine.process.joints`): a
;; move whose phases end by what the robot senses (machine.moves.sensed, wbc_sensed.c; moves.lisp's words), none by the
;; clock. The knees come up and the elbows dig in beside its waist (`:dig`); the spine bends and the upper arms swing under
;; its shoulders, its knees drawn to its chest (`:prop`), its trunk 34 deg up on its elbows. The legs swing down and out as
;; the elbows open (`:up`), and carry its trunk up onto its hands: its elbows alone, their 27 N m, stood at 85 deg under
;; it, its feet in the air, for good, and with the legs held out still they opened in 5 starts of 6 pushed aside. There the
;; hips hold its trunk leant on its hands and draw its heels in (`:sat`). The elbows end bent in `:up`: opened to their
;; stop the trunk went on to plumb and fell back on its hands with 1.25 times its weight.
(defmove floor-sit []
  (let [;; still under its speed (m/s); a goal reached within tol deg; a joint's speed up in ramp and in to its goal over
        ;; arrive (s); a joint that yields told less of its rate from this share of its drive's torque
        still 0.04 tol 3.0 ramp 0.22 arrive 0.10 yields 0.3
        ;; its trunk's pitch its hips hold (deg, forward +), the scoot's own; their gain on it (deg/s a deg) and range (deg)
        leant -28.0 trunk-gain 6.0 hip-lo -130.0 hip-hi -20.0]
    (:constants (:still still :tol tol :ramp ramp :arrive arrive :yield-from yields :trunk-gain trunk-gain
                 :hip-lo hip-lo :hip-hi hip-hi)
     :holds true
     :phases [(:name :dig :yields true :ends :reached :next :prop :within 12.0
               :goals (:hip [-56.0 90.0] :knee [104.0 130.0] :ankle [-20.0 60.0] :neck [30.0 50.0] :spine [20.0 40.0]
                       :hip-roll [6.0 30.0] :hip-yaw [0.0 30.0] :shoulder [-14.0 60.0] :elbow [88.0 130.0]
                       :shoulder-roll [12.0 40.0] :spine-roll [0.0 30.0] :waist [0.0 30.0] :head [0.0 40.0]))
              (:name :prop :yields true :ends :reached :next :up :within 12.0
               :goals (:shoulder [-92.0 110.0] :elbow [92.0 60.0] :hip [-104.0 90.0] :knee [104.0 60.0]
                       :spine [44.0 60.0]))
              (:name :up :yields true :ends :reached :next :sat :within 10.0
               :goals (:shoulder [-70.0 48.0] :elbow [20.0 90.0] :hip [-60.0 110.0] :knee [20.0 160.0] :ankle [0.0 60.0]
                       :spine [40.0 40.0] :shoulder-roll [18.0 40.0] :neck [10.0 40.0]))
              (:name :sat :ends :stilled :next :done :within 10.0
               :goals (:hip [leant 90.0 :trunk] :knee [106.0 70.0] :ankle [-14.0 60.0] :shoulder [-68.0 40.0]
                       :elbow [-5.0 60.0] :spine [0.0 24.0] :neck [0.0 40.0] :shoulder-roll [0.0 30.0]))
              (:name :done :ends :reached :next :done)])))
