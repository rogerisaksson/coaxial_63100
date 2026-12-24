;; =============================================================================
;; FILE: moves.lisp
;; DOMAIN: The robot's Moves on Its Anatomy: a Move's Phases over Its Parts and the Numbers They
;; Take =============================================================================
(defpackage :ortho-dsp.moves
  (:use :ortho-dsp.core)
  (:export #:bed-exit
           #:bed-entry
           #:chair-mount
           #:chair-dismount
           #:scoot))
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
        ;; and fell back)
        trunk -20.0 scoot-trunk 15.0 seated-trunk -5.0 trunk-gain 4.0 hip-lo -130.0 hip-hi -40.0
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
;; till its thighs lie in its trunk's line (hips 0 deg), its back off the foam up to its shoulders: the mattress
;; rubs every part of the robot alike (0.6), so the heels' push moves the robot only while its feet bear more than
;; its back. Bridged to -34 deg the robot's back bore 150-190 N to its feet's 150 and its heels slid back: 4 mm a
;; stroke on the coaxial legs, 0.55 m short of the middle after 12, 24 mm on the gynoid's; in line, pushed at
;; 30 deg/s, 0.13-0.23 m a stroke at four builds, 16 of 16 docks off by 6 cm and 0.1 rad lain within 0.06 m.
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
              (:name :bridge :ends :reached :next :push :again :push :goals (:hip [0.0 75.0] :knee [118.0 48.0]))
              (:name :push :ends :middle :next :set :again :set :goals (:hip [0.0 7.0] :knee [88.0 30.0]))
              (:name :set :ends :stilled :next :straight :again :plant :counts true
               :goals (:hip [-46.0 70.0] :knee [108.0 20.0 :least]))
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
;; at most. Pressed bent where its arm
;; model sets its fists (`seated.fisted`), its fists bore 0-18 N, its seat 0.9 of it,
;; and a stroke moved it 2-3 cm; a stroke for the last 2.3 cm to the middle took the robot's pelvis 5 cm aside. One vault
;; from the front edge on its fists held where they bore left its pelvis 10 cm short with its shoulders at their peak;
;; drawn on to the middle at once it threw the robot off a loose chair. The robot's text's rows wait while it plays
;; (`:holds`): the robot's seat's stage then gives its law where the robot sits.
(defmove chair-mount []
  (let [;; the robot's elbows locked at their stop (deg); still under the robot's speed (m/s); a stroke again while
        ;; this short of the seat's middle (m), the strokes at most; a goal reached within tol deg
        locked -5.0 still 0.01 near 0.03 strokes 6.0 tol 1e-6
        ;; the robot's arms plumb in their shoulders' rolls, the vault's struts
        plumb (:shoulder-roll [0.0 30.0])]
    (:constants (:still still :near near :strokes strokes :tol tol)
     :holds true
     ;; vault rows the robot's pelvis back over its fists; lift sets the robot down as its fists come up; reach
     ;; brings them behind its shoulders and press sets them on the seat; open lifts hands clear and abducts hips;
     ;; lap rests both hands lightly on mid-thighs
     :phases [(:name :vault :ends :middle :next :lift :with [plumb]
               :goals (:shoulder [24.0 36.0] :elbow [locked 42.0] :spine [8.0 35.0]
                       :hip [-90.0 30.0] :knee [90.0 30.0]))
              (:name :lift :ends :stilled :next :open :again :reach :counts true :goals (:elbow [60.0 120.0]))
              (:name :reach :ends :reached :next :press :goals (:shoulder [-16.0 60.0] :elbow [60.0 120.0]))
              (:name :press :ends :reached :next :vault :goals (:shoulder [-16.0 30.0] :elbow [locked 60.0]))
              (:name :open :ends :reached :next :lap
               :goals (:shoulder [-8.0 130.0] :elbow [95.0 120.0] :spine [0.0 35.0] :hip-yaw [12.0 80.0]
                       :hip [-90.0 30.0] :knee [90.0 30.0]))
              (:name :lap :ends :stilled :next :done
               :goals (:shoulder [-8.0 50.0] :elbow [53.2 70.0] :hip-yaw [12.0 40.0] :spine [-4.0 35.0]))
              (:name :done :ends :reached :next :done)])))

;; The robot's way down off that seat onto its feet, as its mount came up onto it - the kernel's
;; arm-dip egress (`xform-overheight-arm-dip-egress`), a move whose phases end by what the robot senses as its
;; mount's. First `:place` lifts the hands clear beside the hips while squaring its legs, `:press` locks the
;; elbows onto the seat to unload the buttocks (as `chair-mount` does), and `:vault` rows the pelvis forward
;; on straight arms toward the front edge before `:lean` plants both feet (`:feet` at 0.82). `:draw` then draws
;; the robot's hips in over its planted feet, its knees folding and its shins leaning, only while its centre of
;; mass and capture point stand behind its soles' back edge (`:over`, its rise's wait's own measure) - none where
;; the lean left them over it. The lean's pose alone left the robot 7 cm short of its soles off seats 0.40 and
;; 0.425 m up, its rise waiting for ever, and 1 cm over them off 0.45 m; leant further at every height (hips
;; -125, shins -24 deg) it rose off 0.40 m and fell forward off 0.45, 8 cm over; its lean itself ended over its
;; soles, its shins were short of where its rise takes them over (plumb off 0.475 m) and it fell 2 s after it stood.
(defmove chair-dismount []
  (let [;; the robot's soles' share planted, as its rise unlatches its seat; a goal reached within tol deg; the robot's legs
        ;; and its arms' rolls squared
        locked -5.0 plant 0.82 tol 1e-6
        square (:hip-roll [0.0 30.0] :hip-yaw [0.0 30.0] :ankle-roll [0.0 30.0] :shoulder-roll [0.0 30.0])]
    (:constants (:plant plant :tol tol)
     :holds true
     :phases [(:name :place :ends :reached :next :press :with [square]
               :goals (:shoulder [-18.0 60.0] :elbow [60.0 120.0] :spine [6.0 60.0]
                       :hip [-90.0 11.0] :knee [90.0 15.0]))
              (:name :press :ends :reached :next :vault :goals (:shoulder [-18.0 30.0] :elbow [locked 80.0]))
              (:name :vault :ends :feet :next :lean
               :goals (:shoulder [-50.0 32.0] :elbow [locked 30.0] :ankle [-5.0 30.0]))
              (:name :lean :ends :reached :next :draw
               :goals (:hip [-114.0 40.0] :ankle [-12.0 40.0] :shoulder [0.0 90.0] :elbow [20.0 90.0]))
              (:name :draw :ends :over :next :done :goals (:knee [110.0 20.0] :ankle [-30.0 20.0]))
              (:name :done :ends :reached :next :done)])))

;; The robot's scoot on the floor as its twist tells it (machine.moves.scoot, wbc_scoot.c): a crab on the
;; robot's seat, heels in turn, then a stroke. Each part's how (:rate its goal at its rate, :end the stroke's end at the
;; robot's way's rate, :start the stroke's start - a hip by its knee's way -, :setting its goal while its foot touches
;; none, :even its pair's mean at its rate - a hip holding the robot's trunk as well, its stance square as the
;; robot sits -, :unseat its goal while the robot's trunk is short of leant back of its lean), goal (deg; `:seat` the
;; robot's shoulders braced at its lean, seated.braced) and rate; each phase over (`:ends` - :reached its goals,
;; :braced those, the robot's fists touching and its trunk at its lean, :set its heel touching or its goals,
;; :stroked the robot's knees at their ends or its twist let go, :asking its twist asking, :off the
;; robot's trunk leant back of its lean, :leaned the robot's trunk within leant of it), the next asked (`:asked`) and
;; idle (`:idle`).
(defmove scoot []
  (let [;; a stroke's knees, deg: folded as the crawl take's most (126), stretched where the robot's hips have gone the
        ;; stroke's length (the robot's text's 0.25 m: 78 deg). A hip lifts its foot to folded as its knee folds to a
        ;; stroke back (folded on the floor, the robot's heels dragged its 0.12-0.21 m forward); stretching to a
        ;; stroke forward it lifts only while its foot touches (lifted to -100, it threw the robot back); a still side's
        ;; foot stays down. A hip sets its foot toward down till it touches; the robot's trunk within leant of its lean
        ;; as the robot braces and once a stroke is over
        fold 126.0 folded -112.0 down -40.0 leant 6.0
        ;; the robot's elbows braced at their stop, deg (their range's -5): locked past straight, a load along the
        ;; robot's arm presses them into it (straight at 0, they gave 17-73 deg as the robot went back over the
        ;; robot's fists and it fell; bent 75 deg to sit it, they folded under it as a heel
        ;; lifted and it fell back)
        locked -5.0
        ;; the robot's trunk's pitch its hips hold, deg (forward +): the crawl take's lean, 47 deg off the
        ;; floor (-40, 35 off it, laid the robot down as its legs lifted); their gain, deg/s a deg, and range,
        ;; deg (its bed exit's, -130: at -115 its hips could flex no further and it fell back).
        ;; A hip holds the robot's trunk only while a foot bears: sat, it lifts the robot's legs instead (a set foot
        ;; rose off the floor again, -84 to -103 deg, and W pulled on one heel; pulling, W went 0.03-0.27 m in 8 s)
        trunk -28.0 gain 12.0 hip-lo -130.0 hip-hi -35.0
        ;; the robot's shoulders sat on straight arms, its fists on the floor behind it (`:seat`, as the
        ;; robot's text's sit braces it: its seat bore 0.85 of it); vaulted, its straight
        ;; arms its struts as its hips open it off its seat till its trunk leans
        ;; leant back of its lean (the robot's pelvis 0.23 m up, as HEAD's set rose it: its shoulders
        ;; alone, at their 40 N m, held -56 to -67 deg and its seat bore 0.39-0.90 of it; opened till the
        ;; robot's arms stood up, its trunk went back to -46 deg and its pelvis to 0.31 m, its
        ;; arms never)
        vaulted -45.0
        ;; rates, deg/s: the robot's limbs in the air, its shoulders, its hips lifting and setting its feet, its squared
        ;; joints, its legs evened
        air-rate 300.0 brace-rate 90.0 lift-rate 120.0 set-rate 60.0 square-rate 120.0 even-rate 30.0
        ;; a foot bears once it takes bear of the robot's weight and touches at skim; a twist asks past ask; a goal is
        ;; reached within tol deg
        bear 0.1 skim 0.02 ask 0.01 tol 1e-6
        ;; a heading's error, deg, a whole way's share of a side (W's pulls turned the robot's 10-12 deg each); a side's
        ;; share of a turn at most turn of its way, the robot's aim a turn's lead ahead as it turns. Ahead or
        ;; where the robot sits a side only pulls, the inner one still (a part pull turns it as a whole one: at a
        ;; share of 0.57 W drifted 22 deg); going back the inner side keeps half its back (still, its leg
        ;; anchored the robot: S+A 0.03 m in 8 s)
        stroke-turn 10.0 turn 1.0 half 0.5
        ;; the robot's legs' rolls and yaws, its shoulders' rolls and its trunk's roll and twist, squared in every
        ;; phase: sat limp, the robot's arms fell in to their stops 30 deg past plumb, its fists together under it,
        ;; and held there it fell back over them in 12 of 13 as it went back
        square (:hip-roll [:rate 0.0 square-rate] :hip-yaw [:rate 0.0 square-rate] :ankle-roll [:rate 0.0 square-rate]
                :shoulder-roll [:rate 0.0 square-rate] :spine-roll [:rate 0.0 square-rate] :waist [:rate 0.0 square-rate] :spine [:rate 0.0 square-rate])
        even (:hip [:even 0.0 even-rate] :knee [:rate fold even-rate] :ankle [:even 0.0 even-rate])
        sat (:shoulder [:rate :seat brace-rate] :elbow [:rate locked brace-rate])
        lift (:hip [:start 0.0 lift-rate] :knee [:start 0.0 air-rate])]
    (:constants (:fold fold :folded folded :down down :leant leant :locked locked :trunk trunk :gain gain
                 :hip-lo hip-lo :hip-hi hip-hi :bear bear :skim skim :ask ask :tol tol
                 :stroke-turn stroke-turn :turn turn :half half)
     ;; a hip not moving holds the robot's trunk. The robot sits as both its feet lift (as HEAD's lift sat the
     ;; robot: none tipped in 10, its shoulders swung back as its feet lifted, 1 of 2); a step (lift,
     ;; set) moves its heel only, every step taken once the robot sits; past the last its arms reach back to
     ;; its seat's brace (dragged round over its fists, A tipped it at 43 deg), or it
     ;; holds where its twist let go; its vault where both heels push
     :phases [(:name :brace :ends :braced :asked :sit :idle :hold :with [sat even square])
              (:name :hold :ends :asking :asked :sit :idle :hold :with [sat even square])
              (:name :sit :ends :reached :asked :lift :idle :lift :with [lift square])
              (:name :lift :ends :reached :asked :set :idle :set :with [lift square])
              (:name :set :ends :set :asked :lift :idle :lift :with [square] :goals (:hip [:setting down set-rate]))
              (:name :reach :ends :reached :asked :vault :idle :hold :with [sat square])
              (:name :vault :ends :off :asked :push :idle :hold :with [square]
               :goals (:hip [:unseat hip-hi set-rate] :shoulder [:rate vaulted brace-rate] :elbow [:rate locked air-rate]))
              (:name :push :ends :stroked :asked :lean :idle :lean :with [square] :goals (:knee [:end 0.0 0.0]))
              (:name :lean :ends :leaned :asked :sit :idle :sit :with [square])])))
