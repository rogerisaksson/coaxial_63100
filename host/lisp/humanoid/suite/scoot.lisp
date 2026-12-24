;; =============================================================================
;; FILE: scoot.lisp
;; DOMAIN: The robot's Scoot on the Floor: a Move's Phases as Its Twist Tells Them (moves.lisp's words)
;; =============================================================================
(defpackage :ortho-dsp.scoot
  (:use :ortho-dsp.core)
  (:export #:scoot))
(in-package :ortho-dsp.scoot)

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
