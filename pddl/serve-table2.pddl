; Reduced from madar_bar/ff-domains/travel-to-shelf at
; https://github.com/SrKastros/task_and_motion_planning/tree/3f3290cda8b8266d67e83ae334e236732569dcd3
; The original uncommented goal serves glass1 filled at table2-left.
(define (problem serve-table2)
  (:domain fadar-bartender)
  (:objects
    fadar - robot
    home shelf table2 - location
    shelf_1 prep-section1 table2-left - section
    glass1 - glass)
  (:init
    (at fadar home)
    (arm-retracted left-hand) (arm-retracted right-hand)
    (free-hand left-hand) (free-hand right-hand)

    (connected home shelf) (connected shelf home)
    (connected shelf preparation-table) (connected preparation-table shelf)
    (connected home table2) (connected table2 home)
    (section-of shelf_1 shelf) (can-reach left-hand shelf_1)
    (section-of prep-section1 preparation-table) (can-reach left-hand prep-section1)
    (section-of table2-left table2) (can-reach left-hand table2-left)
    (section-free prep-section1) (section-free table2-left)

    (obj-at glass1 shelf_1) (glass-empty glass1))
  (:goal (and (obj-at glass1 table2-left) (glass-filled glass1))))
