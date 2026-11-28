; Additional symbolic orders inspired by SrKastros/task_and_motion_planning (3f3290c).
; These extra tables, slots and glasses have no corresponding FADAR simulation fixtures.
(define (problem serve-3-tables)
  (:domain fadar-bartender)
  (:objects
    fadar - robot
    home shelf table2 table1 table3 - location
    shelf_1 prep-section1 table2-left shelf_2 prep-section2 table1-right shelf_3 prep-section3 table3-left - section
    glass1 glass2 glass3 - glass)
  (:init
    (at fadar home)
    (arm-retracted left-hand) (arm-retracted right-hand)
    (free-hand left-hand) (free-hand right-hand)
    (connected home shelf) (connected shelf home)
    (connected shelf preparation-table) (connected preparation-table shelf)
    (connected home table2) (connected table2 home)
    (connected home table1) (connected table1 home)
    (connected home table3) (connected table3 home)
    (connected table2 table1) (connected table1 table2)
    (connected table2 table3) (connected table3 table2)
    (connected table1 table3) (connected table3 table1)
    (section-of shelf_1 shelf) (can-reach left-hand shelf_1)
    (section-of prep-section1 preparation-table) (can-reach left-hand prep-section1)
    (section-free prep-section1)
    (section-of table2-left table2) (can-reach left-hand table2-left)
    (section-free table2-left)
    (obj-at glass1 shelf_1) (glass-empty glass1)
    (section-of shelf_2 shelf) (can-reach right-hand shelf_2)
    (section-of prep-section2 preparation-table) (can-reach right-hand prep-section2)
    (section-free prep-section2)
    (section-of table1-right table1) (can-reach right-hand table1-right)
    (section-free table1-right)
    (obj-at glass2 shelf_2) (glass-empty glass2)
    (section-of shelf_3 shelf) (can-reach left-hand shelf_3)
    (section-of prep-section3 preparation-table) (can-reach left-hand prep-section3)
    (section-free prep-section3)
    (section-of table3-left table3) (can-reach left-hand table3-left)
    (section-free table3-left)
    (obj-at glass3 shelf_3) (glass-empty glass3))
  (:goal (and
    (obj-at glass1 table2-left) (glass-filled glass1)
    (obj-at glass2 table1-right) (glass-filled glass2)
    (obj-at glass3 table3-left) (glass-filled glass3))))
