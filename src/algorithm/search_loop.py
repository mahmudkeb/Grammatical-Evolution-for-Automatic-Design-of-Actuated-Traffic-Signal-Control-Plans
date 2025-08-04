from multiprocessing import Pool
from algorithm.parameters import params
from fitness.evaluation import evaluate_fitness
from stats.stats import stats, get_stats
from utilities.stats import trackers
from operators.initialisation import initialisation
from utilities.algorithm.initialise_run import pool_init
import numpy as np

from algorithm.parameters import params
from representation import individual
from representation.derivation import generate_tree, pi_grow
from representation.individual import Individual
from representation.tree import Tree
from representation.latent_tree import latent_tree_random_ind
from scripts import GE_LR_parser
from utilities.representation.python_filter import python_filter

from initialization.generateFeasibleSignalPlan import generateFeasibleIndividuals
from initialization.generateBnfGrammar import  generateGrammarFile
from initialization.generateInterstages import  generateInterstagesBetweenAllPhases

def search_loop():
    """
    This is a standard search process for an evolutionary algorithm. Loop over
    a given number of generations.
    
    :return: The final population after the evolutionary process has run for
    the specified number of generations.
    """
    max_cycle_length=150
    is_fixed_cycles=1
    vehicle_movements=[21,22,23,24,25,26]
    crosswalks=['"e2"',8,'"f2"',9,'"g2"',8,'"h2"',8,'"i2"',9,'"j2"',8]
    is_use_overlap_method=1
    continues_crossing_crosswalks=[['"e2"', '"f2"']]
    
    inter_green_time_matrix=np.matrix([[0,    6,	5,	6,	5,	6,	0,	0,	4,	0,	0,	7],
    [4,	0,	0,	5,	0,	6,	4,	0,	0,	0,	0,	0],
    [5,	0,	0,	0,	6,	4,	4,	0,	0,	6,	0,	0],
    [4,	5,	0,	0,	0,	5,	0,	0,	0,	0,	0,	6],
    [5,	0,	5,	0,	0,	4,	0,	6,	0,	0,	0,	0],
    [6,	4,	5,	5,	6,	0,	0,	7,	0,	6,	4,	0],
    [0,	9,	9,	0,	0,	0,	0,	0,	0,	0,	0,	0],
    [0,	0,	0,	0,	5,	5,	0,	0,	0,	0,	0,	0],
    [6,	0,	0,	0,	0,	0,	0,	0,	0,	0,	0,	0],
    [0,	0,	4,	0,	0,	4,	0,	0,	0,	0,	0,	0],
    [0,	0,	0,	0,	0,	6,	0,	0,	0,	0,	0,	0],
    [4,	0,	0,	5,	0,	0,	0,	0,	0,	0,	0,	0]])
    
    
    all_feasible_phases=generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,max_cycle_length,is_fixed_cycles,is_use_overlap_method,continues_crossing_crosswalks)
    interstages_list=generateInterstagesBetweenAllPhases(all_feasible_phases,inter_green_time_matrix)
    phase_block_size=15
    #initial genome list 
    g10=generateFeasibleIndividuals(all_feasible_phases,interstages_list,phase_block_size,population_size=params['POPULATION_SIZE'],lower_bound=0, uper_bound=100)
    #g10[0]=np.array([1,15,12,7,14,8,15,16,7,16,7,11,18,16,4,5,15,1,1,3,7,2,11,16,15,5,19,12,8,6,18,11,10,13,2,14,10,7,11,10,15,11,1,12,12,10,11,4,9,7,13,16,16,15,12,7,13,4,16,13,8,1,10,2,13,15,9,17,6,8,9,15,12,10,5,12,18,3,10,14,8,11,11,2,3,0,9,7,10,13,10,17,17,17,3,7,6,8,13,6])
    individuals=[]
    for genome in g10:
        indv_i=Individual(genome.tolist(), None)
        individuals.append(indv_i)
    
    if params['MULTICORE']:
        # initialize pool once, if mutlicore is enabled
        params['POOL'] = Pool(processes=params['CORES'], initializer=pool_init,
                              initargs=(params,))  # , maxtasksperchild=1)

    # Initialise population
    #individuals = initialisation(params['POPULATION_SIZE'])

    # Evaluate initial population
    individuals = evaluate_fitness(individuals)

    # Generate statistics for run so far
    get_stats(individuals)

    # Traditional GE
    for generation in range(1, (params['GENERATIONS']+1)):
        stats['gen'] = generation

        # New generation
        individuals = params['STEP'](individuals)

    if params['MULTICORE']:
        # Close the workers pool (otherwise they'll live on forever).
        params['POOL'].close()

    return individuals


def search_loop_from_state():
    """
    Run the evolutionary search process from a loaded state. Pick up where
    it left off previously.

    :return: The final population after the evolutionary process has run for
    the specified number of generations.
    """
    
    individuals = trackers.state_individuals
    
    if params['MULTICORE']:
        # initialize pool once, if mutlicore is enabled
        params['POOL'] = Pool(processes=params['CORES'], initializer=pool_init,
                              initargs=(params,))  # , maxtasksperchild=1)
    
    # Traditional GE
    for generation in range(stats['gen'] + 1, (params['GENERATIONS'] + 1)):
        stats['gen'] = generation
        
        # New generation
        individuals = params['STEP'](individuals)
    
    if params['MULTICORE']:
        # Close the workers pool (otherwise they'll live on forever).
        params['POOL'].close()
    
    return individuals