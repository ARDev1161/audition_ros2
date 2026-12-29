(define (domain acoustic_demo)
  (:requirements :strips :typing)
  (:types acoustic_class zone)
  (:predicates
    (heard_sound_at ?class - acoustic_class ?place - zone)
    (unrelated ?place - zone)
    (reviewed ?place - zone))
  ;; Demonstration schema only; adapter never calls a planner or executor.
  (:action review_history
    :parameters (?class - acoustic_class ?place - zone)
    :precondition (heard_sound_at ?class ?place)
    :effect (reviewed ?place))
)
