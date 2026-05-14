from __future__ import annotations

from planning.pddl import Action, Problem, apply_action, is_applicable
from planning.utils import Queue

import itertools


# ---------------------------------------------------------------------------
# HTN Infrastructure
# ---------------------------------------------------------------------------


class HLA:
    """
    A High-Level Action (HLA) in HTN planning.

    An HLA is an abstract task that can be refined into sequences of
    more primitive actions (or other HLAs). Each refinement is a list
    of HLA or Action objects.

    name:        Human-readable name for display
    refinements: List of possible refinements, each a list of HLA/Action objects
    """

    def __init__(self, name: str, refinements: list[list] | None = None) -> None:
        self.name = name
        self.refinements = refinements or []

    def __repr__(self) -> str:
        return f"HLA({self.name})"


def is_primitive(action: Action | HLA) -> bool:
    """Return True if action is a primitive (grounded Action), False if it is an HLA."""
    return isinstance(action, Action)


def is_plan_primitive(plan: list[Action | HLA]) -> bool:
    """Return True if every step in the plan is a primitive action."""
    return all(is_primitive(step) for step in plan)


# ---------------------------------------------------------------------------
# Punto 5a – hierarchicalSearch
# ---------------------------------------------------------------------------


def hierarchicalSearch(problem: Problem, hlas: list[HLA]) -> list[Action]:
    """
    HTN planning via BFS over hierarchical plan refinements.

    Start with an initial plan containing a single top-level HLA.
    At each step, find the first non-primitive step in the plan and
    replace it with one of its refinements. Continue until the plan
    is fully primitive and achieves the goal when executed from the
    initial state.

    Returns a list of primitive Action objects, or [] if no plan found.

    Tip: The search space consists of (partial plan, current plan index) pairs.
         Use a Queue (BFS) to explore all refinement choices fairly.
         A plan is a solution when:
           1. It contains only primitive actions (is_plan_primitive), AND
           2. Executing it from the initial state reaches a goal state.
         To simulate execution, apply each action in order using apply_action().
    """
    ### Your code here ###
    frontera_busqueda = Queue()
    frontera_busqueda.push((hlas, problem.initial_state))

    while not frontera_busqueda.isEmpty():
        plan_actual, estado_actual = frontera_busqueda.pop()
        estado_simulado = estado_actual
        indice_hla_encontrada = -1
        
        for i, paso_actual in enumerate(plan_actual):
            if is_primitive(paso_actual):
                if is_applicable(estado_simulado, paso_actual):
                    estado_simulado = apply_action(estado_simulado, paso_actual)
                else:
                    indice_hla_encontrada = -2
                    break
            else:
                indice_hla_encontrada = i
                break
        
        if indice_hla_encontrada == -2:
            continue

        if indice_hla_encontrada == -1:
            if problem.isGoalState(estado_simulado):  # <-- Cambio aquí
                return plan_actual
            continue

        hla_a_refinar = plan_actual[indice_hla_encontrada]
        for refinamiento_posible in hla_a_refinar.refinements:
            nuevo_plan_parcial = plan_actual[:indice_hla_encontrada] + refinamiento_posible + plan_actual[indice_hla_encontrada + 1:]
            frontera_busqueda.push((nuevo_plan_parcial, estado_actual))

    return []
    ### End of your code ###


# ---------------------------------------------------------------------------
# Punto 5b – HLA Definitions
# ---------------------------------------------------------------------------


def build_htn_hierarchy(problem: Problem) -> list[HLA]:
    """
    Build HTN HLAs for the rescue domain.

    The hierarchy defines four HLA types:
      - Navigate(from, to):       Move the robot step by step from one cell to another
      - PrepareSupplies(s, m):    Collect supplies and set them up at the medical post
      - ExtractPatient(p, m):     Pick up the patient and bring them to the medical post
      - FullRescueMission(s,p,m): Complete one rescue: prepare supplies + extract + rescue

    Refinements are built from the ground state to generate concrete Action objects.

    Tip: Refinements for Navigate are all single-step Move sequences between
         adjacent cells. PrepareSupplies and ExtractPatient chain Navigate HLAs
         with primitive PickUp, SetupSupplies, PutDown, and Rescue actions.
    """
    ### Your code here ###
    def obtener_ubicacion(obj, estado):
        for f in estado:
            if f[0] == 'At' and f[1] == obj: return f[2]
        return None

    def obtener_vecinos(celda, estado):
        return [f[2] for f in estado if f[0] == 'Adjacent' and f[1] == celda]

    estado_inicial = problem.initial_state
    ubicacion_robot = obtener_ubicacion('robot', estado_inicial)
    pacientes, suministros, puesto_medico = [], [], None
    
    for f in estado_inicial:
        if f[0] == "MedicalPost": puesto_medico = f[1]
        if f[0] == "At":
            obj = f[1]
            if isinstance(obj, str):
                if 'patient' in obj or obj.startswith('S'): pacientes.append(obj)
                elif 'supplies' in obj or obj.startswith('T'): suministros.append(obj)

    if not puesto_medico or not ubicacion_robot: return []

    cache_nav = {}
    
    def encontrar_camino(origen, destino):
        cola = [(origen, [])]
        visitados = {origen}
        while cola:
            actual, camino = cola.pop(0)
            if actual == destino: return camino
            for vecino in obtener_vecinos(actual, estado_inicial):
                if vecino not in visitados:
                    visitados.add(vecino)
                    cola.append((vecino, camino + [(actual, vecino)]))
        return []

    def crear_navegacion(inicio, fin):
        if (inicio, fin) in cache_nav: return cache_nav[(inicio, fin)]
        
        pasos = encontrar_camino(inicio, fin)
        acciones = []
        for (desde, hasta) in pasos:
            acciones.append(Action(f"Move(robot, {desde}, {hasta})",
                [('At', 'robot', desde), ('Adjacent', desde, hasta), ('Free', hasta)], [],
                [('At', 'robot', hasta), ('Free', desde)],
                [('At', 'robot', desde), ('Free', hasta)]))
        
        hla = HLA(f"Navigate({inicio},{fin})", [acciones] if acciones else [[]])
        cache_nav[(inicio, fin)] = hla
        return hla

    misiones_totales = []
    if suministros:
        insumo = suministros[0]
        ubi_insumo = obtener_ubicacion(insumo, estado_inicial)
        
        nav1 = crear_navegacion(ubicacion_robot, ubi_insumo)
        recoger = Action(f"PickUp(robot, {insumo}, {ubi_insumo})",
             [('At', 'robot', ubi_insumo), ('At', insumo, ubi_insumo), ('HandsFree', 'robot'), ('Pickable', insumo)], [],
             [('Holding', 'robot', insumo)],
             [('At', insumo, ubi_insumo), ('HandsFree', 'robot')])
        
        nav2 = crear_navegacion(ubi_insumo, puesto_medico)
        configurar = Action(f"SetupSupplies(robot, {insumo}, {puesto_medico})",
             [('At', 'robot', puesto_medico), ('MedicalPost', puesto_medico), ('Holding', 'robot', insumo)], [],
             [('SuppliesReady', puesto_medico), ('HandsFree', 'robot')],
             [('Holding', 'robot', insumo)])
        
        hla_prep = HLA("PrepareSupplies", [[nav1, recoger, nav2, configurar], []])

        for paciente in pacientes:
            ubi_paciente = obtener_ubicacion(paciente, estado_inicial)
            
            nav_ini = crear_navegacion(ubicacion_robot, ubi_paciente)
            nav_med = crear_navegacion(puesto_medico, ubi_paciente)
            
            rec_p = Action(f"PickUp(robot, {paciente}, {ubi_paciente})",
                 [('At', 'robot', ubi_paciente), ('At', paciente, ubi_paciente), ('HandsFree', 'robot'), ('Pickable', paciente)], [],
                 [('Holding', 'robot', paciente)],
                 [('At', paciente, ubi_paciente), ('HandsFree', 'robot')])
            
            nav_fin = crear_navegacion(ubi_paciente, puesto_medico)
            
            dejar_p = Action(f"PutDown(robot, {paciente}, {puesto_medico})",
                 [('At', 'robot', puesto_medico), ('Holding', 'robot', paciente)], [],
                 [('At', paciente, puesto_medico), ('HandsFree', 'robot')],
                 [('Holding', 'robot', paciente)])
            
            rescatar = Action(f"Rescue(robot, {paciente}, {puesto_medico})",
                 [('At', 'robot', puesto_medico), ('At', paciente, puesto_medico), ('MedicalPost', puesto_medico), ('SuppliesReady', puesto_medico)], [],
                 [('Rescued', paciente)],
                 [('At', paciente, puesto_medico)])
            
            hla_ext = HLA(f"ExtractPatient({paciente})", [[nav_ini, rec_p, nav_fin, dejar_p, rescatar], [nav_med, rec_p, nav_fin, dejar_p, rescatar]])
            mision = HLA(f"FullRescueMission({paciente})", [[hla_prep, hla_ext]])
            misiones_totales.append(mision)

    if not misiones_totales:
        return []
        
    permutaciones = list(itertools.permutations(misiones_totales))
    refinamientos_raiz = [list(permutacion) for permutacion in permutaciones]
    
    root_hla = HLA("FullMultiRescueMission", refinamientos_raiz)
    return [root_hla]
    ### End of your code ###
