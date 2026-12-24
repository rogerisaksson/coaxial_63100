;; =============================================================================
;; FILE: moves.lisp
;; DOMAIN: The robot's Moves on Its Anatomy: a Move's Phases over Its Parts and the Numbers They
;; Take =============================================================================
(defpackage :ortho-dsp.moves
  (:use :ortho-dsp.core)
  (:export #:bed-exit
           #:bed-entry
           #:chair-mount
           #:chair-dismount))
(in-package :ortho-dsp.moves)

;; A move (`defmove`) is a function of the robot's body's numbers to its table: its numbers (`:constants`) and its
;; phases, each its name, its seconds (none: it never ends by the clock), the phase after it, each part's goal (deg)
;; and how it goes - `:blend` over the phase from where it began, `:follow` the robot's sensed angle and the goal
;; past it, `:toward` drawn toward its goal from the robot's sensed angle by the pull at most, else its rate (deg/s)
;; -, past an edge its parts' own (`:over`), the trunk's pitch the robot's hips hold (deg, forward +) or none. The
;; robot's joints play it on the robot's anatomy (machine.moves.anatomy, wbc_anatomy.c) as the loop's moves
;; (machine.process.joints.MOVES).

;; The robot's way out of a bed over its end (machine.moves.bedexit, wbc_bedexit.c): sat up on the robot's
;; arms, scooted to the edge, seated there.
(defmove bed-exit []
  (let [;; a stroke: the shoulders from set to push (deg) as the knees pull from stretched to pulled; its phases' s
        set -10.0 push -40.0 stretched 10.0 pulled 60.0 push-s 0.8 stretch-s 0.4 slide-s 0.6
        ;; the robot's trunk's pitch its hips hold stroking, scooting and seated, deg (forward +, its law's
        ;; modal.pitched); their gain, deg/s a deg, and range, deg (scooting they fold past 100: held there it rose
        ;; and fell back). Scooted 15 deg forward with its shoulders' drives on its chest the robot came off its seat onto
        ;; its feet and rocked from 19 deg to -20, its law took it over at 0.17 m/s and it fell in 3 of 9; 5 to 10 deg
        ;; forward, or 0.6 s more to sit still, handed over at 0.02-0.04 and stood
        trunk -20.0 scoot-trunk 10.0 seated-trunk -5.0 trunk-gain 4.0 hip-lo -130.0 hip-hi -40.0
        ;; past the edge: the robot's shanks' share of its weight under which they hang; its knees drawing its
        ;; buttocks to its feet (tuck, deg); a pull's most past where they are (`:toward`), deg; seated: its soles'
        ;; share and its knees' fold, deg; the strokes at most
        shin-share 0.02 tuck 105.0 pull 8.0 sole-share 0.25 knee-seat 100.0 strokes 30.0
        ;; seated, the robot's knees and ankles, deg, scooted to on its heels at the frame's face (the low chair's
        ;; seat, 104 and -20, sits its hips 0.26 m behind its ankles); its legs settling and the scoot, s. The
        ;; robot's trunk 20 deg forward stood it on its toes and threw it back onto the bed,
        ;; 25 slid it off its end; the robot's arms brought forward as it scooted, 3 of 7 starts fell
        seated-knee 108.0 seated-ankle -28.0 settle-s 0.5 scoot-s 1.5
        ;; past the edge the robot's knees fold to tuck and its ankles to 0 at the push's rates
        tucked (:knee [tuck 120.0] :ankle [0.0 60.0])]
    (:constants (:trunk-gain trunk-gain :hip-lo hip-lo :hip-hi hip-hi :shin-share shin-share :pull pull
                 :sole-share sole-share :knee-seat knee-seat :strokes strokes)
     ;; the sit-up: the elbows under the shoulders, their rolls at rest - lain limp, the robot's arms lie where they
     ;; fell -, legs straight; the arms lifting the robot as the hips fold, its
     ;; shoulders opened to -60 as a human's hands stay on the bed beside the hips (Lying Down from Sitting: its upper
     ;; arms 15-32 deg behind plumb) - opened to -120 they swung 97 deg back and the hands 0.5 m over the mattress
     ;; as the trunk rose, and the robot stood off a 0.475 m bed in 2 of 2 where it had fallen. The
     ;; robot's hands set by its hips. A stroke: the push (to the settle once the robot is seated), the legs
     ;; stretched, the arms forward again. The robot's legs settling, its heels down the frame's face; the scoot.
     ;; The robot's law's seat
     :phases [(:name :under :seconds 1.5 :next :up
               :goals (:hip [0.0 :blend] :knee [5.0 :blend] :shoulder [-90.0 :blend] :elbow [90.0 :blend]
                       :shoulder-roll [0.0 :blend]))
              (:name :up :seconds 1.5 :next :place
               :goals (:hip [-75.0 :blend] :shoulder [-60.0 :blend] :elbow [30.0 :blend]))
              (:name :place :seconds 1.0 :next :push :goals (:shoulder [set :blend] :elbow [0.0 :blend]) :trunk trunk)
              (:name :push :seconds push-s :next :stretch
               :goals (:shoulder [push (/ (abs (- push set)) (- push-s 0.1))] :knee [pulled 120.0] :elbow [0.0 200.0]
                       :ankle [0.0 60.0])
               :over tucked :trunk trunk)
              (:name :stretch :seconds stretch-s :next :slide :goals (:knee [stretched 150.0] :ankle [0.0 80.0])
               :over tucked :trunk trunk)
              (:name :slide :seconds slide-s :next :push
               :goals (:shoulder [set (/ (abs (- push set)) (- slide-s 0.1))])
               :over tucked :trunk trunk)
              (:name :settle :seconds settle-s :next :scoot :goals tucked :trunk trunk)
              (:name :scoot :seconds scoot-s :next :seat :goals (:knee [seated-knee :blend] :ankle [seated-ankle :blend])
               :trunk scoot-trunk)
              (:name :seat :seconds 1.0 :next :done
               :goals (:knee [seated-knee :blend] :ankle [seated-ankle :blend] :shoulder [25.0 :blend]
                       :elbow [19.0 :blend] :spine [-30.0 :blend])
               :trunk seated-trunk)
              (:name :done :next :done)])))

;; The robot's way into a bed over its end to its middle, told by where the robot lies on it - a move whose phases end
;; by what the robot senses (machine.moves.sensed, wbc_sensed.c): each phase ends by what it senses (`:ends` -
;; :reached its pose, :feet planted or that, :pulled the robot's pelvis in or that and it still, :lying that and
;; past its pitch, :stilled that and still, :middle at the middle or that), none by the clock; each part's goal
;; (deg) and rate (deg/s), `:least` no straighter than it is, a phase's shared goals first (`:with`); the phase after
;; it and the one while a stroke is due (`:again`), the phase that counts a stroke (`:counts`) - the puppet's program's
;; poses (machine.process.joints' PROGRAMS), its heels drawn in from the robot's stretch at its first stroke's pace.
;; The robot's text goes on under it (`:holds`): its flat stage runs under it so the robot's rest limps it on
;; the foam as it ends (held back, the robot's rise after it was never said). The bridge lifts the robot's pelvis
;; till its thighs lie in its trunk's line (hips 0 deg), its back off the foam up to its shoulders, and stands it on
;; its toes with its feet drawn in under its knees (136 deg, its ankles pointed 35): the mattress rubs every part of
;; the robot alike, 0.6 at rest and 0.45 once it slides, so what bears less slides first and goes on sliding, and
;; the push moves the robot only while its feet bear more than its head and back. Bridged to -34 deg its back bore
;; 150-190 N to its feet's 150 and its heels slid back: 4 mm a stroke, 0.55 m short of the middle after 12. In line
;; on its whole soles, its knees at 118, its centre of mass stood midway from its head to its feet and which slid was
;; a toss: 0.21 m a stroke, and 0.01-0.03 with its shoulders' drives on its chest, 1.4 kg more, its feet bearing 0.43
;; to 0.51 - it lay 0.6 m short, slid off the bed's end as it rose, and stood in 6 of 11. On its toes its feet bear
;; 0.64-0.73 of it: 0.20-0.30 m a stroke whatever its hips, neck and pace (11 variants of 12).
;; As the robot's legs push it in (`:pull`) its hips open toward its lie at the pull's own pace, whatever the bed's
;; height: told the puppet's -75 deg they opened off a bed 0.45 m up, where the robot sits folded -85, and folded
;; further off one 0.50 m up, where it sits -69 - its trunk pitched 73 deg forward as its legs straightened, it
;; stood up off the bed and fell (3 of 3; lain at the bed's middle and risen again in 3 of 3 with its hips opening).
;; Lain, the robot lifts its legs onto the bed folded (`:up`: knees to 110 deg at 150 deg/s as the hips fold), its
;; feet by its buttocks as a human's: told straight (knees 6 deg) the robot's legs stood 60-80 deg up in the air;
;; folded, the robot lay on 33 of 33 beds 0.35-0.475 m up and stood tall off 32 of 33, as straight.
(defmove bed-entry []
  (let [;; the robot's feet's share of its weight planted; its pelvis pulled in from the bed's end (m); still under its speed
        ;; (m/s: lying still 0.000-0.003, the robot's pull 0.3-0.6); lying past its pitch (deg: flat -97 to -102);
        ;; a stroke again while this short of the middle (m), the strokes at most; a goal reached within tol deg
        plant 0.05 pull-in 0.30 still 0.01 lain -90.0 near 0.03 strokes 12.0 tol 1e-6
        ;; the robot's trunk straightened; its legs square, their hips' roll and yaw at zero, its arms by its sides
        trunk (:spine [0.0 20.0] :waist [0.0 20.0] :neck [0.0 20.0])
        square (:hip-roll [0.0 15.0] :hip-yaw [0.0 15.0]) sided (:shoulder-roll [0.0 30.0])]
    (:constants (:plant plant :pull-in pull-in :still still :lain lain :near near :strokes strokes :tol tol)
     :holds false
     :phases [(:name :feet :ends :feet :next :pull :again :pull :with [sided]
               :goals (:knee [95.0 9.0] :ankle [0.0 30.0]))
              (:name :pull :ends :pulled :next :lie :again :lie :with [sided]
               :goals (:shoulder [30.0 83.0] :elbow [0.0 30.0] :hip [-10.0 22.0] :knee [30.0 114.0] :ankle [0.0 46.0]))
              (:name :lie :ends :lying :next :up :again :up
               :goals (:shoulder [0.0 40.0] :elbow [5.0 45.0] :hip [-10.0 50.0] :knee [15.0 45.0]))
              (:name :up :ends :reached :next :fold :again :fold :goals (:hip [-75.0 90.0] :knee [110.0 115.0]))
              (:name :fold :ends :reached :next :lower :again :lower :goals (:knee [146.0 120.0]))
              (:name :lower :ends :reached :next :shove :again :shove :goals (:hip [-60.0 50.0]))
              (:name :shove :ends :reached :next :stretch :again :stretch :goals (:hip [-35.0 42.0] :knee [100.0 83.0]))
              (:name :stretch :ends :stilled :next :straight :again :draw :with [trunk]
               :goals (:knee [10.0 125.0] :hip [-5.0 85.0]))
              (:name :draw :ends :reached :next :bridge :again :bridge :with [square]
               :goals (:hip [-56.0 95.0] :knee [146.0 135.0]))
              (:name :plant :ends :reached :next :bridge :again :bridge :with [square]
               :goals (:hip [-56.0 35.0] :knee [146.0 95.0]))
              (:name :bridge :ends :reached :next :push :again :push
               :goals (:hip [0.0 75.0] :knee [136.0 48.0] :ankle [-35.0 90.0]))
              (:name :push :ends :middle :next :set :again :set :goals (:hip [0.0 7.0] :knee [100.0 40.0]))
              (:name :set :ends :stilled :next :straight :again :plant :counts true
               :goals (:hip [-46.0 70.0] :knee [108.0 20.0 :least] :ankle [0.0 60.0]))
              (:name :straight :ends :reached :next :done :again :done :with [trunk square]
               :goals (:knee [6.0 120.0] :hip [-3.0 80.0]))
              (:name :done :ends :reached :next :done :again :done)])))

;; The robot's way up onto a seat too high for its feet, from its front edge, the robot's fists on it beside the
;; robot's hips - the kernel's arm vault (`xform-overheight-arm-vault-ingress`) and its ratchet back to the seat's
;; middle (`ratchet-carpal-seat-replant` :stop-at-seat-centroid), a move whose phases end by what the robot senses as
;; its bed entry's: each phase ends by what it senses (`:ends` - :reached its pose, :stilled that and the robot
;; still, :middle the robot's pelvis at the seat's middle as a look takes it or its pose reached); each part's goal
;; (deg) and rate (deg/s), a puppet's program's poses at its pace from the robot's sit (a part's larger side's change
;; over its beat's seconds: the vault 0.65 s, the hang 3). A stroke: the vault rows the robot's pelvis back over its
;; fists on its arms locked straight at their stop (`locked`, as its floor scoot braces them), the lift sets it down as
;; its fists come up, the reach brings them over the seat under its shoulders and the press lowers them straight onto
;; it - plumb under its shoulders, sat on the seat, its arms reach 7 cm past it, their load along them through its
;; shoulders, so they bear it whole off its seat (pressed 20 deg ahead, its shoulders gave and its fists bore 22-35
;; N) - again while its pelvis is more than near short of the middle and its last stroke brought it nearer, strokes
;; at most. The robot's shoulders' rolls set its fists `in`, first as `:gather` lifts them off where its text sought
;; them, its trunk leaning forward, then at each press; the lift lets them out. On plumb arms they stand 0.276 m aside of
;; the robot's middle, the chair's half seat is 0.303 and the robot sits up to 5 cm aside: a fist past the edge bore
;; 8-13 % of the stroke, the other rowed the robot 16 cm aside or off the seat (5 sits of 8 uneven, 1 fallen). Set in,
;; each bore 44-56 % and the robot stayed within 2 cm of its line; rolled in under load they bore 36 and 64 %; set down
;; anew by the press, the robot's trunk went back 23 deg and a sit took 2-3 strokes for 1. Pressed bent where its arm
;; model sets its fists (`seated.fisted`), its fists bore 0-18 N, its seat 0.9 of it,
;; and a stroke moved it 2-3 cm; a stroke for the last 2.3 cm to the middle took the robot's pelvis 5 cm aside. One vault
;; from the front edge on its fists held where they bore left its pelvis 10 cm short with its shoulders at their peak;
;; drawn on to the middle at once it threw the robot off a loose chair. The robot's text's rows wait while it plays
;; (`:holds`): the robot's seat's stage then gives its law where the robot sits.
(defmove chair-mount []
  (let [;; the robot's elbows locked at their stop (deg); still under the robot's speed (m/s); a stroke again while
        ;; this short of the seat's middle (m), the strokes at most; a goal reached within tol deg
        locked -5.0 still 0.01 near 0.03 strokes 6.0 tol 1e-6
        ;; the robot's shoulders' rolls that set its fists in (deg): straight, its arms pass its hips 1 cm off them
        in -3.5]
    (:constants (:still still :near near :strokes strokes :tol tol :set-in in)
     :holds true
     ;; gather draws the fists in over the seat; vault rows the robot's pelvis back over them; lift sets the robot
     ;; down as they come up; reach brings them behind its shoulders and press sets them on the seat; open lifts
     ;; hands clear and abducts hips; lap rests both hands lightly on mid-thighs
     :phases [(:name :gather :ends :reached :next :vault
               :goals (:shoulder [-38.0 60.0] :elbow [50.0 120.0] :shoulder-roll [in 30.0] :spine [8.0 35.0]))
              (:name :vault :ends :middle :next :lift
               :goals (:shoulder [24.0 36.0] :elbow [locked 42.0] :spine [8.0 35.0]
                       :hip [-90.0 30.0] :knee [90.0 30.0]))
              (:name :lift :ends :stilled :next :open :again :reach :counts true
               :goals (:elbow [60.0 120.0] :shoulder-roll [0.0 30.0]))
              (:name :reach :ends :reached :next :press :goals (:shoulder [-16.0 60.0] :elbow [60.0 120.0]))
              (:name :press :ends :reached :next :vault
               :goals (:shoulder [-16.0 30.0] :elbow [locked 60.0] :shoulder-roll [in 30.0]))
              (:name :open :ends :reached :next :lap
               :goals (:shoulder [-8.0 130.0] :elbow [95.0 120.0] :spine [0.0 35.0] :hip-yaw [12.0 80.0]
                       :hip [-90.0 30.0] :knee [90.0 30.0]))
              (:name :lap :ends :stilled :next :done
               :goals (:shoulder [-8.0 50.0] :elbow [53.2 70.0] :hip-yaw [12.0 40.0] :spine [-4.0 35.0]))
              (:name :done :ends :reached :next :done)])))

;; The robot's way down off that seat onto its feet, as its mount came up onto it - the kernel's
;; arm-dip egress (`xform-overheight-arm-dip-egress`), a move whose phases end by what the robot senses as its
;; mount's. First `:place` lifts the hands clear beside the hips while squaring its legs, `:press` locks the
;; elbows onto the seat to unload the buttocks, its fists set in (as `chair-mount` does), and `:vault` rows the pelvis forward
;; on straight arms toward the front edge before `:lean` plants both feet (`:feet` at 0.82). `:draw` then draws
;; the robot's hips in over its planted feet, its knees folding and its shins leaning, only while its centre of
;; mass and capture point stand behind its soles' back edge (`:over`, its rise's wait's own measure) - none where
;; the lean left them over it. The lean's pose alone left the robot 7 cm short of its soles off seats 0.40 and
;; 0.425 m up, its rise waiting for ever, and 1 cm over them off 0.45 m; leant further at every height (hips
;; -125, shins -24 deg) it rose off 0.40 m and fell forward off 0.45, 8 cm over; its lean itself ended over its
;; soles, its shins were short of where its rise takes them over (plumb off 0.475 m) and it fell 2 s after it stood.
;; With its shoulders' drives on its chest, 1.4 kg more, hips at -114 deg took its centre of mass 5 cm over its soles at
;; 0.24 m/s and it fell forward off 0.47 m in 2 starts of 5; at -108 in none.
(defmove chair-dismount []
  (let [;; the robot's soles' share planted, as its rise unlatches its seat; a goal reached within tol deg; the robot's legs
        ;; and its arms' rolls squared
        locked -5.0 plant 0.82 tol 1e-6 in -3.5
        square (:hip-roll [0.0 30.0] :hip-yaw [0.0 30.0] :ankle-roll [0.0 30.0] :shoulder-roll [0.0 30.0])]
    (:constants (:plant plant :tol tol)
     :holds true
     :phases [(:name :place :ends :reached :next :press :with [square]
               :goals (:shoulder [-18.0 60.0] :elbow [60.0 120.0] :spine [6.0 60.0]
                       :hip [-90.0 11.0] :knee [90.0 15.0]))
              (:name :press :ends :reached :next :vault
               :goals (:shoulder [-18.0 30.0] :elbow [locked 80.0] :shoulder-roll [in 30.0]))
              (:name :vault :ends :feet :next :lean
               :goals (:shoulder [-50.0 32.0] :elbow [locked 30.0] :ankle [-5.0 30.0]))
              (:name :lean :ends :reached :next :draw
               :goals (:hip [-108.0 40.0] :ankle [-12.0 40.0] :shoulder [0.0 90.0] :elbow [20.0 90.0]
                       :shoulder-roll [0.0 30.0]))
              (:name :draw :ends :over :next :done :goals (:knee [110.0 20.0] :ankle [-30.0 20.0]))
              (:name :done :ends :reached :next :done)])))
