;; =============================================================================
;; FILE: floor_entry.lisp
;; DOMAIN: The robot's Way down onto the Floor: Folded over Its Heels onto Its Seat, back on Its Hands, Its Elbows, Its Back
;; =============================================================================
(defpackage :ortho-dsp.floor-entry
  (:use :ortho-dsp.core)
  (:export #:floor-entry))
(in-package :ortho-dsp.floor-entry)

;; The robot's way down onto the floor from the crouch its law stoops to (motion.lisp's lie_floor): a move whose phases end
;; by what the robot senses (machine.moves.sensed, wbc_sensed.c; moves.lisp's words), none by the clock. Tipped back from
;; a squat and let fall its head met the floor at 3.7 m/s.
;; The robot squats, its ankles holding its capture point over its soles (`:poise`), its arms ahead (`:squat`), and folds
;; its spine as far as it goes (`:fold`): so folded its centre of mass stays over its heels till its seat is 6 to 10 cm
;; over the floor, 18 with its trunk straight, and it lands on it at 3 times its weight for 8. The ankles open and take the
;; seat down (`:down`) till the trunk comes up past `tipped`. The robot rolls back over its seat from there, and its arms,
;; thrown back as it does (`:swing`), meet the floor behind it: begun once it sat still they came too late from 4 of 11
;; stands, and it hit its back at 11 times its weight. The hips open till the hands bear (`:plant`), the elbows bend and let
;; the trunk down onto them (`:lower`), and the back, the head last and never on the floor, comes down as they slide out and
;; the legs stretch, one after the other (`:lay`).
(defmove floor-entry []
  (let [;; still under its speed (m/s); a goal reached within tol deg; a joint's speed up in ramp and in to its goal over
        ;; arrive (s); a joint that yields told less of its rate from this share of its drive's torque
        still 0.04 tol 3.0 ramp 0.22 arrive 0.12 yields 0.3
        ;; its trunk's pitch (deg, forward +) as its seat lands; its hands' share that catches it, or its trunk back past leant
        tipped 26.0 catch 0.10 leant -62.0
        ;; its ankles' gain on its capture point (deg/s a m) and range (deg)
        poise-gain 1000.0 ankle-lo -48.0 ankle-hi 30.0]
    (:constants (:still still :tol tol :ramp ramp :arrive arrive :yield-from yields :tipped tipped :catch catch
                 :leant leant :poise-gain poise-gain :ankle-lo ankle-lo :ankle-hi ankle-hi)
     :holds true
     :phases [(:name :squat :ends :reached :next :fold :within 12.0
               :goals (:knee [150.0 60.0] :ankle [0.0 120.0 :poise] :hip [-124.0 62.0] :hip-roll [10.0 40.0]
                       :shoulder [84.0 70.0] :elbow [6.0 60.0] :spine [64.0 60.0] :neck [-20.0 40.0]))
              (:name :fold :ends :reached :next :down :within 8.0
               :goals (:knee [152.0 60.0] :ankle [-0.05 120.0 :poise] :hip [-126.0 40.0] :shoulder [104.0 60.0]
                       :elbow [2.0 60.0] :spine [82.0 50.0] :neck [-34.0 40.0]))
              (:name :down :ends :tipped :next :swing :within 8.0
               :goals (:knee [152.0 60.0] :ankle [-8.0 28.0] :hip [-126.0 40.0]))
              (:name :swing :ends :reached :next :plant :within 16.0
               :goals (:shoulder [-40.0 300.0] :elbow [70.0 260.0] :shoulder-roll [30.0 120.0] :spine [66.0 40.0]
                       :neck [-10.0 60.0]))
              (:name :plant :yields true :ends :hands :next :lower :within 4.0
               :goals (:shoulder [-62.0 140.0] :shoulder-roll [20.0 60.0] :elbow [8.0 200.0] :spine [50.0 30.0]
                       :hip [-66.0 44.0] :knee [116.0 40.0] :ankle [-24.0 50.0] :neck [20.0 60.0]))
              (:name :lower :yields true :ends :reached :next :lay :within 12.0
               :goals (:elbow [104.0 76.0] :shoulder [-76.0 20.0] :hip [-56.0 25.0] :knee [100.0 30.0]
                       :spine [36.0 20.0] :neck [36.0 40.0]))
              (:name :lay :yields true :ends :stilled :next :done :within 8.0
               :near (:hip [-20.0 40.0] :knee [36.0 66.0])
               :far (:hip [-46.0 34.0] :knee [92.0 40.0])
               :goals (:shoulder [-24.0 48.0] :elbow [24.0 66.0] :shoulder-roll [24.0 40.0] :spine [0.0 32.0]
                       :neck [4.0 28.0]))
              (:name :done :ends :reached :next :done)])))
