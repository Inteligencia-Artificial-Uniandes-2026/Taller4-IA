from __future__ import annotations

from planning.pddl import Action, Problem, apply_action, is_applicable
from planning.utils import Queue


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
            if problem.goal_test(estado_simulado):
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
    def obtener_ubicacion_objeto(objeto_buscado, estado_actual):
        for predicado in estado_actual:
            if predicado.startswith(f"At({objeto_buscado},"):
                try:
                    return predicado.split('(')[1].split(')')[0].split(',')[1].strip()
                except:
                    continue
        return None

    def obtener_vecinos_celda(celda_origen, estado_actual):
        celdas_adyacentes = []
        for predicado in estado_actual:
            if predicado.startswith(f"Adjacent({celda_origen},"):
                try:
                    celdas_adyacentes.append(predicado.split('(')[1].split(')')[0].split(',')[1].strip())
                except:
                    continue
        return celdas_adyacentes

    estado_inicial = problem.initial_state
    ubicacion_robot = obtener_ubicacion_objeto('robot', estado_inicial)
    
    lista_pacientes = []
    lista_suministros = []
    puesto_medico = None
    
    for predicado in estado_inicial:
        if predicado.startswith("MedicalPost("):
            puesto_medico = predicado.split('(')[1].split(')')[0].strip()
        if predicado.startswith("At("):
            partes_predicado = predicado.split('(')[1].split(')')[0].split(',')
            objeto_identificado = partes_predicado[0].strip()
            if objeto_identificado.startswith('S'): lista_pacientes.append(objeto_identificado)
            elif objeto_identificado.startswith('T'): lista_suministros.append(objeto_identificado)

    if not puesto_medico or not ubicacion_robot: return []

    cache_navegacion = {}
    
    def crear_hla_navegacion(origen, destino):
        clave_par = (origen, destino)
        if clave_par in cache_navegacion: return cache_navegacion[clave_par]
        
        refinamientos_navegacion = []
        if destino in obtener_vecinos_celda(origen, estado_inicial):
            refinamientos_navegacion.append([Action(f"Move(robot, {origen}, {destino})", ['robot', origen, destino])])
        
        for celda_vecina in obtener_vecinos_celda(origen, estado_inicial):
            if celda_vecina != destino:
                movimiento_inicial = Action(f"Move(robot, {origen}, {celda_vecina})", ['robot', origen, celda_vecina])
                navegacion_restante = crear_hla_navegacion(celda_vecina, destino)
                refinamientos_navegacion.append([movimiento_inicial, navegacion_restante])
        
        nueva_hla_navegacion = HLA(f"Navigate({origen},{destino})", refinamientos_navegacion)
        cache_navegacion[clave_par] = nueva_hla_navegacion
        return nueva_hla_navegacion

    lista_misiones_completas = []
    if lista_suministros:
        suministro_disponible = lista_suministros[0] 
    else:
        None
    
    if suministro_disponible:
        ubicacion_suministro = obtener_ubicacion_objeto(suministro_disponible, estado_inicial)
        
        nav_robot_suministro = crear_hla_navegacion(ubicacion_robot, ubicacion_suministro)
        accion_recoger = Action(f"PickUp(robot, {suministro_disponible}, {ubicacion_suministro})", ['robot', suministro_disponible, ubicacion_suministro])
        nav_suministro_medico = crear_hla_navegacion(ubicacion_suministro, puesto_medico)
        accion_configurar = Action(f"SetupSupplies(robot, {suministro_disponible}, {puesto_medico})", ['robot', suministro_disponible, puesto_medico])
        hla_preparar_insumos = HLA("PrepareSupplies", [[nav_robot_suministro, accion_recoger, nav_suministro_medico, accion_configurar]])

        for paciente_actual in lista_pacientes:
            ubicacion_paciente = obtener_ubicacion_objeto(paciente_actual, estado_inicial)
            
            nav_inicio_paciente = crear_hla_navegacion(ubicacion_robot, ubicacion_paciente)
            nav_medico_paciente = crear_hla_navegacion(puesto_medico, ubicacion_paciente)
            
            accion_recoger_paciente = Action(f"PickUp(robot, {paciente_actual}, {ubicacion_paciente})", ['robot', paciente_actual, ubicacion_paciente])
            nav_paciente_medico = crear_hla_navegacion(ubicacion_paciente, puesto_medico)
            accion_dejar_paciente = Action(f"PutDown(robot, {paciente_actual}, {puesto_medico})", ['robot', paciente_actual, puesto_medico])
            accion_rescatar = Action(f"Rescue(robot, {paciente_actual}, {puesto_medico})", ['robot', paciente_actual, puesto_medico])
            
            hla_extraer_paciente = HLA(f"ExtractPatient({paciente_actual})", [
                [nav_inicio_paciente, accion_recoger_paciente, nav_paciente_medico, accion_dejar_paciente, accion_rescatar],
                [nav_medico_paciente, accion_recoger_paciente, nav_paciente_medico, accion_dejar_paciente, accion_rescatar]
            ])
            
            mision_rescate_total = HLA(f"FullRescueMission({paciente_actual})", [[hla_preparar_insumos, hla_extraer_paciente]])
            lista_misiones_completas.append(mision_rescate_total)

    return lista_misiones_completas
    ### End of your code ###
