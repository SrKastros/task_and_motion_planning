; Adapted for FADAR from SrKastros/task_and_motion_planning, revision
; 3f3290cda8b8266d67e83ae334e236732569dcd3, madar_bar/ff-domains/madar_world.pddl.
(define (domain fadar-bartender)
  (:requirements :strips :typing)
  (:types robot location section hand glass order)
  (:constants left-hand right-hand - hand preparation-table - location)

  (:predicates
    (at ?r - robot ?l - location)
    (connected ?from ?to - location)
    (section-of ?s - section ?l - location)
    (can-reach ?h - hand ?s - section)
    (section-free ?s - section)
    (arm-retracted ?h - hand)
    (hand-at ?h - hand ?s - section)
    (free-hand ?h - hand)
    (holding ?h - hand ?g - glass)
    (obj-at ?g - glass ?s - section)
    (glass-empty ?g - glass)
    (glass-filled ?g - glass)
    (enabled ?g - glass)
    (placement ?g - glass ?s - section)
    (requested ?o - order ?g - glass ?s - section)
    (next-order ?previous ?next - order)
    (pending ?o - order)
    (served ?o - order))

  (:action move
    :parameters (?r - robot ?from ?to - location)
    :precondition (and (at ?r ?from) (connected ?from ?to)
                       (arm-retracted left-hand) (arm-retracted right-hand))
    :effect (and (not (at ?r ?from)) (at ?r ?to)))

  (:action approach_section
    :parameters (?r - robot ?h - hand ?l - location ?s - section)
    :precondition (and (at ?r ?l) (section-of ?s ?l) (can-reach ?h ?s)
                       (arm-retracted left-hand) (arm-retracted right-hand))
    :effect (and (hand-at ?h ?s) (not (arm-retracted ?h))))

  (:action retractarm
    :parameters (?r - robot ?h - hand ?l - location ?s - section)
    :precondition (and (at ?r ?l) (section-of ?s ?l) (hand-at ?h ?s))
    :effect (and (arm-retracted ?h) (not (hand-at ?h ?s))))

  (:action pick
    :parameters (?r - robot ?h - hand ?g - glass ?s - section)
    :precondition (and (hand-at ?h ?s) (free-hand ?h) (enabled ?g) (obj-at ?g ?s))
    :effect (and (holding ?h ?g) (section-free ?s)
                 (not (free-hand ?h)) (not (obj-at ?g ?s))))

  (:action place
    :parameters (?r - robot ?h - hand ?g - glass ?s - section)
    :precondition (and (hand-at ?h ?s) (holding ?h ?g) (section-free ?s) (placement ?g ?s))
    :effect (and (obj-at ?g ?s) (free-hand ?h)
                 (not (holding ?h ?g)) (not (section-free ?s))))

  (:action prepare_drink
    :parameters (?r - robot ?g - glass ?s - section)
    :precondition (and (at ?r preparation-table) (section-of ?s preparation-table)
                       (obj-at ?g ?s) (glass-empty ?g)
                       (free-hand left-hand) (free-hand right-hand)
                       (arm-retracted left-hand) (arm-retracted right-hand))
    :effect (and (glass-filled ?g) (not (glass-empty ?g))))

  (:action serve_order
    :parameters (?r - robot ?g - glass ?s - section ?o - order)
    :precondition (and (requested ?o ?g ?s) (enabled ?g) (hand-at left-hand ?s)
                       (free-hand left-hand) (obj-at ?g ?s) (glass-filled ?g))
    :effect (and (served ?o) (not (enabled ?g))))

  (:action start_next_order
    :parameters (?previous ?next - order ?g - glass ?s - section)
    :precondition (and (next-order ?previous ?next) (served ?previous)
                       (pending ?next) (requested ?next ?g ?s))
    :effect (and (enabled ?g) (not (pending ?next)))))
