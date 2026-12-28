;; =============================================================================
;; FILE: bed_exit.lisp
;; DOMAIN: The robot's Way out of a Bed: Up over Its Elbows onto Its Hands, Lifted to Its Heels, Pulled over the Edge
;; =============================================================================
(defpackage :ortho-dsp.bed-exit
  (:use :ortho-dsp.core)
  (:export #:bed-exit))
(in-package :ortho-dsp.bed-exit)

;; The robot's way out of a bed to a seat on the edge ahead of its feet, a move whose phases end by what the robot
;; senses (machine.moves.sensed, wbc_sensed.c; moves.lisp's words), none by the clock, played by the robot's text's
;; sit-up (`:joint-program`, bed_lean.lisp), its text's rows waiting while it plays. What drags on the foam holds the
;; robot, so what is to move is borne off it. The knees come up and the elbows dig in beside its waist (`:wake`); the
;; feet lift its pelvis (`:lift`) and the upper arms swing under its shoulders (`:stroke`): the robot hangs between
;; elbows and feet and goes 0.2 m in half a second, where seven strokes sat up on straight arms, its buttocks
;; dragging, took it 0.03 m each and 11 s of the 22 its rise took. The legs go out as the arms push its trunk up onto
;; its hands (`:out`, `:up`); leant back on them it plants its feet, lifts itself on hands and feet and folds its
;; knees, its pelvis at its heels (`:plant`, `:crab`, `:fold`), again till the edge is near enough for its legs to go
;; over - nearer, its feet had no room left on the bed and a second one rolled it over off its side. One foot after
;; the other goes over the edge (`:over-near`, `:over-far`) and the knees fold about it (`:pull`), the heels on the
;; bed's end drawing it to the edge, again while it is short of it; the trunk comes upright over its feet on the
;; floor in one swing (`:scoot`, `:swing`): its hands set down first, whether they were needed or not, stopped that,
;; and it sat up short of the edge or rolled over, 2 of 12. Where its feet do not bear there, hung at the edge, its
;; hips do not bring its trunk up and it slid off the bed's end: its hands are set down by its hips, elbows bent
;; (`:prop`), and its elbows, straightening, bring it up (`:press`). Sat up with the edge still a palm and more ahead
;; of its pelvis, its feet draw it on (`:draw`): from there its trunk leant for good over feet that bore nothing, 2
;; of 25. From the pull on the feet are to come down flat: toes first they bore nothing and it slid off the edge. The
;; trunk is held leant on its hands by its hips (`:trunk`) from the first foot planted till its feet are down:
;; upright as its legs went out, its hands bore nothing, it rolled 20 deg to a side and off the bed in 5 of 11 lies.
;; Both sides go nearly together, the near one ahead: half a second apart its pelvis turned 26 deg. The hands are set
;; out to its sides (out): at 10 deg it rolled over in 2 of 11 where its lie was askew. The angle is the body's: with the
;; chest's drives 25 mm further back and the trunk 0.3 kg lighter, 20 deg let it roll 80 off the bed in 4 of 9 rises as its
;; far leg went over the edge, sat on one buttock and one hand; 22 holds the roll under 16 (27 of 27), and from 24 on it
;; sits level, slides less and ends short of the edge (3 of 9 rose). The first strokes yield
;; (`:yields`): a joint is told less of its rate as its drive nears all its torque. What each phase asks (`:from`)
;; was laid from how the robot lay as each began in rises that went well, 0.10 m aside of the bed's middle to 0.13
;; the other way: told each phase's own next, it rose from no farther than 0.07.
(defmove bed-exit []
  (let [;; still under its speed (m/s); a goal reached within tol deg; its legs go over the edge ahead of its feet once this
        ;; near it (m), its trunk comes up once short-of; the strokes at most; at the edge this short of it (m)
        still 0.02 tol 2.0 near 0.58 short-of 0.34 strokes 9.0 short 0.10 outward 1.0
        ;; borne by its feet's share; fallen back past this pitch (deg)
        bear 0.45 fallen -72.0
        ;; a joint's speed up in ramp and in to its goal over arrive (s); the share of its drive's torque it yields from
        ramp 0.22 arrive 0.10 yield-from 0.3
        ;; its hips' gain on its trunk's pitch (deg/s a deg) and range (deg): folded to -118 as its trunk hung back, they
        ;; threw it off the edge as it came up
        trunk-gain 4.0 hip-lo -104.0 hip-hi -20.0
        ;; its trunk leant on its hands (deg); its trunk's bend and turn to the near side, its head's; its hips' stance and
        ;; its hands' out
        leant -38.0 bend 5.0 twist 8.0 nod 12.0 apart 6.0 out 22.0
        ;; seated: the low chair's knees and ankles that bring its heels to the frame's face
        seated-knee 108.0 seated-ankle -28.0
        ;; still this far from the edge (m) as it sits, its feet draw it on
        seated 0.12]
    (:constants (:still still :tol tol :strokes strokes :short short :outward outward :bear bear
                 :ramp ramp :arrive arrive :yield-from yield-from :trunk-gain trunk-gain :hip-lo hip-lo
                 :hip-hi hip-hi)
     :phases [(:name :wake :ends :reached :within 14.0
               :near (:hip [-50.0 80.0] :knee [104.0 150.0]) :far (:hip [-44.0 70.0] :knee [96.0 130.0])
               :goals (:ankle [-35.0 60.0] :neck [20.0 50.0] :spine [6.0 30.0] :hip-roll [apart 30.0]
                       :hip-yaw [0.0 30.0] :shoulder [-12.0 40.0] :elbow [84.0 130.0] :shoulder-roll [10.0 30.0]
                       :head [nod 40.0]))
              (:name :lift :ends :bears :from (:elbow [60.0 160.0]) :yields true :within 10.0
               :goals (:hip [-14.0 100.0] :knee [112.0 60.0] :ankle [-35.0 60.0] :neck [24.0 40.0] :spine [0.0 30.0]
                       :shoulder [-24.0 60.0] :elbow [92.0 100.0]))
              (:name :stroke :ends :reached :from (:elbow [60.0 160.0]) :yields true :within 12.0
               :near (:shoulder [-96.0 110.0]) :far (:shoulder [-90.0 100.0])
               :goals (:elbow [92.0 60.0] :hip [-34.0 50.0] :knee [140.0 70.0] :ankle [-28.0 40.0] :neck [30.0 40.0]
                       :spine-roll [bend 20.0] :waist [twist 30.0]))
              (:name :out :ends :reached :from (:shoulder [-150.0 -70.0] :elbow [60.0 160.0]) :yields true :within 16.0
               :near (:hip [-56.0 90.0] :knee [76.0 140.0] :ankle [-10.0 90.0])
               :far (:hip [-54.0 70.0] :knee [104.0 110.0] :ankle [-16.0 60.0])
               :goals (:elbow [88.0 60.0]))
              (:name :up :ends :reached :from (:shoulder [-150.0 -70.0] :elbow [60.0 160.0]) :yields true :within 10.0
               :near (:shoulder [-64.0 48.0] :elbow [8.0 105.0] :knee [26.0 80.0])
               :far (:shoulder [-62.0 46.0] :elbow [10.0 100.0] :knee [30.0 100.0])
               :goals (:hip [-66.0 40.0] :ankle [0.0 60.0] :neck [16.0 40.0] :spine [10.0 40.0]
                       :shoulder-roll [out 40.0] :spine-roll [0.0 30.0] :waist [0.0 40.0] :head [0.0 40.0]))
              (:name :plant :ends :reached :from (:shoulder [-95.0 -40.0] :elbow [-10.0 45.0])
               :while (:pitch [fallen 90.0]) :within 16.0
               :near (:knee [80.0 130.0] :ankle [-14.0 60.0]) :far (:knee [70.0 105.0] :ankle [-10.0 50.0])
               :goals (:hip-roll [apart 60.0] :hip [leant 90.0 :trunk] :shoulder [-60.0 40.0] :elbow [4.0 60.0]))
              (:name :crab :ends :reached :from (:knee [30.0 104.0]) :while (:pitch [fallen 90.0])
               :within 12.0
               :near (:knee [106.0 80.0]) :far (:knee [106.0 120.0])
               :goals (:hip-roll [apart 60.0] :hip [-68.0 70.0] :ankle [-14.0 50.0] :shoulder [-66.0 30.0] :elbow [0.0 60.0]
                       :spine-roll [0.0 20.0] :waist [0.0 30.0]))
              (:name :fold :ends :reached :while (:pitch [fallen 90.0]) :counts true :within 8.0
               :goals (:hip-roll [apart 60.0] :hip [-78.0 40.0] :knee [126.0 60.0] :ankle [-20.0 40.0] :shoulder [-68.0 30.0]))
              (:name :over-near :ends :reached :from (:short [-9.0 near] :knee [88.0 160.0])
               :while (:pitch [fallen 90.0]) :within 16.0
               :near (:knee [66.0 130.0] :ankle [0.0 80.0])
               :goals (:hip [-42.0 60.0 :trunk] :shoulder [-62.0 40.0] :elbow [2.0 60.0] :spine [14.0 40.0]))
              (:name :over-far :ends :reached :from (:knee-near [40.0 96.0] :knee-far [84.0 160.0])
               :while (:pitch [fallen 90.0]) :within 16.0
               :near (:knee [80.0 60.0] :ankle [-14.0 50.0]) :far (:knee [70.0 140.0] :ankle [-8.0 60.0])
               :goals (:hip [-42.0 60.0 :trunk] :shoulder [-60.0 40.0]))
              (:name :pull :ends :reached :from (:knee [40.0 96.0]) :while (:pitch [fallen 90.0]) :counts true
               :within 8.0
               :goals (:hip [-26.0 70.0 :trunk] :knee [104.0 90.0] :ankle [-26.0 60.0] :shoulder [-56.0 40.0]
                       :elbow [0.0 60.0]))
              (:name :scoot :ends :edge
               :from (:short [-9.0 short-of] :knee-near [84.0 130.0] :soles [0.15 9.0] :pitch [-31.0 90.0])
               :while (:pitch [fallen 90.0]) :within 6.0
               :goals (:hip [-4.0 60.0 :trunk] :knee [seated-knee 60.0] :ankle [seated-ankle 50.0]))
              (:name :swing :ends :stilled :from (:short [-9.0 short-of] :knee-near [84.0 130.0] :pitch [-42.0 90.0])
               :while (:pitch [fallen 90.0]) :within 4.0
               :goals (:hip [-7.0 50.0 :trunk] :knee [seated-knee 60.0] :ankle [seated-ankle 50.0] :shoulder [20.0 50.0]
                       :elbow [19.0 50.0] :spine [-30.0 50.0]))
              (:name :prop :ends :reached :from (:short [-9.0 short-of] :knee-near [84.0 130.0] :pitch [-35.0 -12.0])
               :while (:pitch [fallen -12.0]) :within 8.0
               :goals (:shoulder [-34.0 100.0] :elbow [54.0 130.0] :hip [-62.0 60.0] :knee [96.0 60.0] :ankle [seated-ankle 50.0]))
              (:name :press :ends :reached :from (:elbow [30.0 120.0]) :while (:pitch [-46.0 90.0]) :within 8.0
               :goals (:shoulder [-28.0 30.0] :elbow [-4.0 60.0] :hip [-74.0 40.0] :knee [seated-knee 40.0]))
              (:name :seat :ends :stilled :from (:short [-9.0 short-of] :knee-near [84.0 130.0] :pitch [-26.0 90.0])
               :while (:pitch [fallen 90.0]) :within 4.0
               :goals (:hip [-7.0 50.0 :trunk] :knee [seated-knee 60.0] :ankle [seated-ankle 50.0] :shoulder [20.0 50.0]
                       :elbow [19.0 50.0] :spine [-30.0 50.0]))
              (:name :draw :ends :reached :from (:short [seated short-of] :knee-near [84.0 130.0] :pitch [-26.0 90.0])
               :while (:pitch [fallen 90.0]) :counts true :within 6.0
               :goals (:hip [16.0 60.0 :trunk] :knee [124.0 50.0] :ankle [-42.0 50.0] :shoulder [40.0 60.0] :elbow [19.0 50.0]
                       :spine [-10.0 50.0]))
              (:name :done :ends :reached :from (:short [-9.0 seated] :shoulder [0.0 60.0]))])))
