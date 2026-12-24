;; =============================================================================
;; FILE: moves.lisp
;; DOMAIN: The robot's Moves on Its Anatomy: a Move's Phases over Its Parts and the Numbers They
;; Take =============================================================================
(defpackage :ortho-dsp.moves
  (:use :ortho-dsp.core)
  (:export #:chair-mount
           #:chair-dismount))
(in-package :ortho-dsp.moves)

;; A move (`defmove`) is a function of the robot's body's numbers to its table: its numbers (`:constants`) and its
;; phases, none by the clock - each its name, how it ends by what the robot senses (`:ends`), the phase after it
;; (`:next`) and the one a stroke still due goes back to (`:again`), each part's goal (deg) and rate (deg/s), both
;; sides' (`:goals`, `:with`) or the near and the far one's (`:near`, `:far`), a part no straighter than it is
;; (`:least`) or a hip that holds the trunk's pitch at its goal (`:trunk`). What a phase may ask besides (`:within`,
;; `:counts`, `:swaps`, `:grips`, `:shifts`, `:yields`, `:falls`, `:short-of`): machine.moves.sensed, whose tables they
;; are. The robot's joints play them on its anatomy (machine.moves.anatomy, wbc_anatomy.c) as the loop's moves
;; (machine.process.joints.MOVES).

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
