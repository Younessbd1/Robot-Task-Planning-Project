"""Tests unitaires du module MDP de planification de taches."""

from pacr_interfaces.srv import GetAction

from pacr_solutions.task_planner import (
    TaskAction,
    ModeleMDPTaskPlanning,
    ParametresDuree,
    TaskPlannerMDP,
)


def _durees() -> ParametresDuree:
    return ParametresDuree(
        pick=5.0,
        place=5.0,
        transform=10.0,
        wait=1.0,
        goto_speed_mps=0.8,
        goto_overhead_s=1.0,
    )


def _modele() -> ModeleMDPTaskPlanning:
    return ModeleMDPTaskPlanning(
        invalid_action_penalty=100.0,
        durees=_durees(),
    )


def test_value_iteration_converge_et_politique_non_vide():
    planner = TaskPlannerMDP(
        gamma=0.98,
        epsilon=1e-6,
        max_iterations=1000,
        invalid_action_penalty=100.0,
        durees=_durees(),
    )

    assert 1 <= planner.iterations <= 1000
    assert planner.policy
    assert planner.compute_action(
        GetAction.Request.R_START1,
        GetAction.Request.O_START1,
    ) == int(TaskAction.PICK)


def test_preconditions_actions():
    modele = _modele()

    assert not modele.est_action_valide(
        (GetAction.Request.R_WORKSHOP1, GetAction.Request.O_START1),
        TaskAction.PICK,
    )
    assert not modele.est_action_valide(
        (GetAction.Request.R_START1, GetAction.Request.O_CARRIED_UNTRANSFORMED),
        TaskAction.TRANSFORM,
    )
    assert not modele.est_action_valide(
        (GetAction.Request.R_WORKSHOP1, GetAction.Request.O_CARRIED_TRANSFORMED),
        TaskAction.PLACE,
    )


def test_transition_place_stochastique_50_50():
    modele = _modele()

    etat = (
        GetAction.Request.R_START1,
        GetAction.Request.O_CARRIED_TRANSFORMED,
    )
    distribution = modele.transition(etat, TaskAction.PLACE)

    assert distribution == {
        (GetAction.Request.R_START1, GetAction.Request.O_START1): 0.5,
        (GetAction.Request.R_START1, GetAction.Request.O_START2): 0.5,
    }
    assert abs(sum(distribution.values()) - 1.0) < 1e-12


def test_transitions_invalides_self_loop_et_penalite_forte():
    modele = _modele()

    etat = (
        GetAction.Request.R_WORKSHOP1,
        GetAction.Request.O_START1,
    )
    assert not modele.est_action_valide(etat, TaskAction.PICK)
    assert modele.transition(etat, TaskAction.PICK) == {etat: 1.0}

    recompense = modele.recompense(etat, TaskAction.PICK)
    assert recompense == -(5.0 + 100.0)


def test_goto_respecte_strictement_les_arcs_valides():
    modele = _modele()

    etat_start1 = (GetAction.Request.R_START1, GetAction.Request.O_START1)
    assert modele.est_action_valide(etat_start1, TaskAction.GOTO_INTERMEDIARY1)
    assert not modele.est_action_valide(etat_start1, TaskAction.GOTO_INTERMEDIARY2)

    etat_inter1 = (GetAction.Request.R_INTERMEDIARY1, GetAction.Request.O_START1)
    assert modele.est_action_valide(etat_inter1, TaskAction.GOTO_INTERMEDIARY2)

    etat_other = (GetAction.Request.R_OTHER, GetAction.Request.O_START1)
    assert modele.est_action_valide(etat_other, TaskAction.GOTO_INTERMEDIARY2)
    assert not modele.est_action_valide(etat_other, TaskAction.GOTO_INTERMEDIARY1)


def test_fallback_wait_sur_etat_hors_modele_ou_no_object():
    planner = TaskPlannerMDP(
        gamma=0.98,
        epsilon=1e-6,
        max_iterations=1000,
        invalid_action_penalty=100.0,
        durees=_durees(),
    )

    assert planner.compute_action(999, GetAction.Request.O_START1) == int(TaskAction.WAIT)
    assert planner.compute_action(
        GetAction.Request.R_START1,
        GetAction.Request.O_NO_OBJECT,
    ) == int(TaskAction.WAIT)
