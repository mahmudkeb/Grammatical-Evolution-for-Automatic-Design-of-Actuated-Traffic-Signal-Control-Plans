# -*- coding: utf-8 -*-
"""
Created on Sat Nov  6 22:25:01 2021

@author: smahmudk
"""

'''

Copyright 2020 Ryan (Mohammad) Solgi

Permission is hereby granted, free of charge, to any person obtaining a copy of 
this software and associated documentation files (the "Software"), to deal in 
the Software without restriction, including without limitation the rights to use, 
copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the 
Software, and to permit persons to whom the Software is furnished to do so, 
subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR 
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, 
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL 
THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER 
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, 
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE 
SOFTWARE.

'''

###############################################################################
###############################################################################
###############################################################################
import gc


import numpy as np
import sys
import time
from func_timeout import func_timeout, FunctionTimedOut
import matplotlib.pyplot as plt
from algorithm.parameters import  set_params
from initialization.generateFeasibleSignalPlan import generateFeasibleIndividuals
from initialization.generateBnfGrammar import  generateGrammarFile
from initialization.generateInterstages import  generateInterstagesBetweenAllPhases
import copy
import pickle
import gc
###############################################################################
###############################################################################
###############################################################################

class geneticalgorithm():
    
    '''  Genetic Algorithm (Elitist version) for Python
    
    An implementation of elitist genetic algorithm for solving problems with
    continuous, integers, or mixed variables.
    
    
    
    Implementation and output:
        
        methods:
                run(): implements the genetic algorithm
                
        outputs:
                output_dict:  a dictionary including the best set of variables
            found and the value of the given function associated to it.
            {'variable': , 'function': }
            
                report: a list including the record of the progress of the
                algorithm over iterations

    '''
    #############################################################
    def __init__(self,start_time, function, dimension, variable_type='bool', \
                 variable_boundaries=None,\
                 variable_type_mixed=None, \
                 function_timeout=13,\
                 algorithm_parameters={'max_num_iteration': None,\
                                       'population_size':100,\
                                       'mutation_probability':0.1,\
                                       'elit_ratio': 0.01,\
                                       'crossover_probability': 0.5,\
                                       'parents_portion': 0.3,\
                                       'crossover_type':'uniform',\
                                       'max_iteration_without_improv':None},\
                     convergence_curve=True,\
                         progress_bar=True):


        '''
        @param function <Callable> - the given objective function to be minimized
        NOTE: This implementation minimizes the given objective function. 
        (For maximization multiply function by a negative sign: the absolute 
        value of the output would be the actual objective function)
        
        @param dimension <integer> - the number of decision variables
        
        @param variable_type <string> - 'bool' if all variables are Boolean; 
        'int' if all variables are integer; and 'real' if all variables are
        real value or continuous (for mixed type see @param variable_type_mixed)
        
        @param variable_boundaries <numpy array/None> - Default None; leave it 
        None if variable_type is 'bool'; otherwise provide an array of tuples 
        of length two as boundaries for each variable; 
        the length of the array must be equal dimension. For example, 
        np.array([0,100],[0,200]) determines lower boundary 0 and upper boundary 100 for first 
        and upper boundary 200 for second variable where dimension is 2.
        
        @param variable_type_mixed <numpy array/None> - Default None; leave it 
        None if all variables have the same type; otherwise this can be used to
        specify the type of each variable separately. For example if the first 
        variable is integer but the second one is real the input is: 
        np.array(['int'],['real']). NOTE: it does not accept 'bool'. If variable
        type is Boolean use 'int' and provide a boundary as [0,1] 
        in variable_boundaries. Also if variable_type_mixed is applied, 
        variable_boundaries has to be defined.
        
        @param function_timeout <float> - if the given function does not provide 
        output before function_timeout (unit is seconds) the algorithm raise error.
        For example, when there is an infinite loop in the given function. 
        
        @param algorithm_parameters:
            @ max_num_iteration <int> - stoping criteria of the genetic algorithm (GA)
            @ population_size <int> 
            @ mutation_probability <float in [0,1]>
            @ elit_ration <float in [0,1]>
            @ crossover_probability <float in [0,1]>
            @ parents_portion <float in [0,1]>
            @ crossover_type <string> - Default is 'uniform'; 'one_point' or 
            'two_point' are other options
            @ max_iteration_without_improv <int> - maximum number of 
            successive iterations without improvement. If None it is ineffective
        
        @param convergence_curve <True/False> - Plot the convergence curve or not
        Default is True.
        @progress_bar <True/False> - Show progress bar or not. Default is True.
        
        for more details and examples of implementation please visit:
            https://github.com/rmsolgi/geneticalgorithm
  
        '''
        self.__name__=geneticalgorithm
        #############################################################
        # input function
        assert (callable(function)),"function must be callable"     
        
        self.f=function
        #############################################################
        #dimension
        
        self.dim=int(dimension)
        #####################################################################

        #############################################################
        # input variable type
        
        assert(variable_type=='bool' or variable_type=='int' or\
               variable_type=='real'), \
               "\n variable_type must be 'bool', 'int', or 'real'"
       #############################################################
        # input variables' type (MIXED)     

        if variable_type_mixed is None:
            
            if variable_type=='real': 
                self.var_type=np.array([['real']]*self.dim)
            else:
                self.var_type=np.array([['int']]*self.dim)            

 
        else:
            assert (type(variable_type_mixed).__module__=='numpy'),\
            "\n variable_type must be numpy array"  
            assert (len(variable_type_mixed) == self.dim), \
            "\n variable_type must have a length equal dimension."       

            for i in variable_type_mixed:
                assert (i=='real' or i=='int'),\
                "\n variable_type_mixed is either 'int' or 'real' "+\
                "ex:['int','real','real']"+\
                "\n for 'boolean' use 'int' and specify boundary as [0,1]"
                

            self.var_type=variable_type_mixed
        #############################################################
        # input variables' boundaries 

            
        if variable_type!='bool' or type(variable_type_mixed).__module__=='numpy':
                       
            assert (type(variable_boundaries).__module__=='numpy'),\
            "\n variable_boundaries must be numpy array"
        
            assert (len(variable_boundaries)==self.dim),\
            "\n variable_boundaries must have a length equal dimension"        
        
        
            for i in variable_boundaries:
                assert (len(i) == 2), \
                "\n boundary for each variable must be a tuple of length two." 
                assert(i[0]<=i[1]),\
                "\n lower_boundaries must be smaller than upper_boundaries [lower,upper]"
            self.var_bound=variable_boundaries
        else:
            self.var_bound=np.array([[0,1]]*self.dim)
 
        ############################################################# 
        #Timeout
        self.funtimeout=float(function_timeout)
        ############################################################# 
        #convergence_curve
        if convergence_curve==True:
            self.convergence_curve=True
        else:
            self.convergence_curve=False
        ############################################################# 
        #progress_bar
        if progress_bar==True:
            self.progress_bar=True
        else:
            self.progress_bar=False
        ############################################################# 
        ############################################################# 
        # input algorithm's parameters
        
        self.param=algorithm_parameters
        
        self.pop_s=int(self.param['population_size'])
        
        assert (self.param['parents_portion']<=1\
                and self.param['parents_portion']>=0),\
        "parents_portion must be in range [0,1]" 
        
        self.par_s=int(self.param['parents_portion']*self.pop_s)
        trl=self.pop_s-self.par_s
        if trl % 2 != 0:
            self.par_s+=1
               
        self.prob_mut=self.param['mutation_probability']
        
        assert (self.prob_mut<=1 and self.prob_mut>=0), \
        "mutation_probability must be in range [0,1]"
        
        
        self.prob_cross=self.param['crossover_probability']
        assert (self.prob_cross<=1 and self.prob_cross>=0), \
        "mutation_probability must be in range [0,1]"
        
        assert (self.param['elit_ratio']<=1 and self.param['elit_ratio']>=0),\
        "elit_ratio must be in range [0,1]"                
        
        trl=self.pop_s*self.param['elit_ratio']
        if trl<1 and self.param['elit_ratio']>0:
            self.num_elit=1
        else:
            self.num_elit=int(trl)
            
        assert(self.par_s>=self.num_elit), \
        "\n number of parents must be greater than number of elits"
        
        if self.param['max_num_iteration']==None:
            self.iterate=0
            for i in range (0,self.dim):
                if self.var_type[i]=='int':
                    self.iterate+=(self.var_bound[i][1]-self.var_bound[i][0])*self.dim*(100/self.pop_s)
                else:
                    self.iterate+=(self.var_bound[i][1]-self.var_bound[i][0])*50*(100/self.pop_s)
            self.iterate=int(self.iterate)
            if (self.iterate*self.pop_s)>10000000:
                self.iterate=10000000/self.pop_s
        else:
            self.iterate=int(self.param['max_num_iteration'])
        
        self.c_type=self.param['crossover_type']
        assert (self.c_type=='uniform' or self.c_type=='one_point' or\
                self.c_type=='two_point'),\
        "\n crossover_type must 'uniform', 'one_point', or 'two_point' Enter string" 
        
        
        self.stop_mniwi=False
        if self.param['max_iteration_without_improv']==None:
            self.mniwi=self.iterate+1
        else: 
            self.mniwi=int(self.param['max_iteration_without_improv'])
        ####################################
        #additional things
        
        self.best_in_each_iteration_np=np.zeros([self.dim+1,self.param['max_num_iteration']])
        self.best_in_each_iteration=[]
        self.start_time=time.time()
        
        ############################################################# 
    def run(self):
        max_cycle_length=150
        is_fixed_cycles=0
        vehicle_movements=[1,1,23,2,2,20,3,3,27,4,1,23,5,2,20,6,2,34,7,3,-1,8,3,-1] 
        crosswalks=['"a"',16.00,'"b"',15.40 ,'"c"', 10.60,'"d"',7.60,'"e"',19.55,'"f"',12.40,'"g"',10.40,'"h"',8.55]
        is_use_overlap_method=1
        continues_crossing_crosswalks=[]
        transit_priority_movement=[7,8]
        pedMaxRedTime=195
        
        inter_green_time_matrix=np.array([[0,0,5,0,4,6,0,0,4,0,0,0,0,7,0,0],
            [0,0,6,7,6,4,5,4,4,0,0,8,0,0,0,0],
            [7,6,0,4,5,6,6,6,0,0,4,0,0,8,0,8],
            [0,4,6,0,0,5,0,0,0,7,0,0,5,0,0,0],
            [7,7,5,0,0,5,4,6,0,0,0,0,5,0,0,8],
            [4,5,6,7,6,0,5,5,0,7,0,8,0,0,5,0],
            [0,6,6,0,5,5,0,0,0,8,0,0,5,0,0,0],
            [0,5,5,0,5,6,0,0,5,0,0,0,0,8,0,0],
            [14,14,0,0,0,0,0,14,0,0,0,0,0,0,0,0],
            [0,0,0,11,0,11,11,0,0,0,0,0,0,0,0,0],
            [0,0,9,0,0,0,0,0,0,0,0,0,0,0,0,0],
            [0,4,0,0,0,4,0,0,0,0,0,0,0,0,0,0],
            [0,0,0,16,16,0,16,0,0,0,0,0,0,0,0,0],
            [9,0,9,0,0,0,0,9,0,0,0,0,0,0,0,0],
            [0,0,0,0,0,9,0,0,0,0,0,0,0,0,0,0],
            [0,0,5,0,6,0,0,0,0,0,0,0,0,0,0,0]])
        
        
        if __name__ == "__main__":
            set_params(sys.argv[1:])  # exclude the ponyge.py arg itself
            #mane()
            
        all_feasible_phases,all_feasible_phases_at_BNF=generateGrammarFile(inter_green_time_matrix,vehicle_movements,crosswalks,max_cycle_length,is_fixed_cycles,is_use_overlap_method,continues_crossing_crosswalks,transit_priority_movement,pedMaxRedTime)
        #interstages_list=generateInterstagesBetweenAllPhases(all_feasible_phases,inter_green_time_matrix,int(len(vehicle_movements)/3))
        phase_block_size=19
        max_n_vars=154# max solution vector length
        with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\interstages_list_obj.sav', 'rb') as input:
            interstages_list = pickle.load(input)
        
        # with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\initial_pop_object_1.sav', 'rb') as input:
        #     initial_pop_1 = pickle.load(input) 
        # with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\initial_pop_object_2.sav', 'rb') as input:
        #     initial_pop_2 = pickle.load(input) 
        # with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\initial_pop_object_3.sav', 'rb') as input:
        #     initial_pop_3 = pickle.load(input)
        
        with open(r'C:\Users\smahmudk\OneDrive - Technion\Desktop\Phd\AfterCandincyExam\Code\GE - Transit priority\src\initial_pop_objectafternoon.sav', 'rb') as input:
            initial_pop = pickle.load(input)
        
        ############################################################# 
        # Initial Population
        
        self.integers=np.where(self.var_type=='int')
        self.reals=np.where(self.var_type=='real')
        #g13=np.array([12,1,19,81,19,43,54,45,19,71,67,39,35,85,56,93,72,37,88,96,53,21,80,4,30,39,29,43,32,36,35,3,14,59,42,17,23,5,32,51,11,23,21,18,7,19,94,23,1,63,45,49,4,5,52,35,78,5,61,21,21,69,99,22,11,10,40,53,27,45,34,4,57,50,27,25,27,19,57,41,7,27,3,1,32,6,37,38,19,52,22,11,18,23,10,3,20,18,27,68,46,43,36,36,11,1,11,32,63,26,0,20,9,56,34     ,18,0,0,0,28,0,0,0,0,0,0,0,0,47,0,32,0,0,0])

        g13_tbt=np.array([12,  1,19,81,19,43,54,45,19,71,67,39,35,85,56,93,72,37,88,96,       53,21,80,4,30,39,29,43,32,36,35,3,14,59,42,17,23,5,32           ,51,11,24,21,18,7,19,94,23,1,63,45,49,4,5,52,35,78,5,            19,57,41,7,27,3,1,32,6,37,38,19,52,22,11,18,23,10,3,        20,18,27,68,46,43,36,36,11,1,11,32,63,26,0,20,9,56,34     ,18,0,0,0,28,0,0,0,0,0,0,0,0,47,0,32,0,0,0])

        g14=np.array([22,1,75,55,86,49,99,83,89,7,35,58,20,44,16,1,88,51,54,80,51,11,11,26,10,24,95,44,58,34,18,12,75,16,34,14,9,46,0,19,63,62,29,75,27,4,8,0,26,7,39,61,44,87,98,37,12,35,21,39,20,20,7,34,95,21,31,35,48,18,12,30,13,12,40,22,44,53,10,40,20,46,82,16,72,34,90,21,59,8,41,5,30,14,64,90,0,0,90,0,0,29,0,0,0,95,0,0,0,76,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,33,0,99,0,0,0,0,0,0,0,0,0,0,0,60,66,0,0,0,0,0,0,0,0,82,0,0,0,0,0,2,0,0,0])
        g15=np.array([93,        21,27,1,89,67,54,8,95,7,98,66,38,53,34,29,54,73,6,2,       19,37,80,25,43,50,66,25,96,42,9,24,57,44,8,6,37,6,32,    51,13,29,79,14,44,16,16,26,4,47,24,70,74,41,24,43,57,31,    1,0,14,32,48,4,16,44,27,44,52,89,39,24,34,1,25,91,18,       52,34,40,37,28,30,41,33,0,32,6,53,22,1,34,9,30,32,6,          18,7,40,24,51,47,20,19,41,29,22,21,42,1,21,6,25,18,17])

        g15_tbt=np.array([93,   51,13,29,79,14,44,16,16,26,4,47,24,70,74,41,24,43,57,31,   21,27,1,89,67,54,8,95,7,98,66,38,53,34,29,54,73,6,2,       19,37,80,25,43,50,66,25,96,42,9,24,57,44,8,6,37,6,32,        53,34,40,37,28,30,41,33,0,32,6,53,22,1,34,9,30,32,6,        0,0,14,32,48,4,16,44,27,44,52,89,39,24,34,1,25,91,18,         18,7,40,24,51,47,20,19,41,29,22,21,42,1,21,6,25,18,17])

        g16=np.array([44,19,15,85,79,0,42,84,19,81,71,19,26,79,90,89,50,26,59,82,21,12,19,6,60,4,53,50,4,34,53,30,7,21,30,5,10,31,99,1,19,1,92,38,92,96,43,17,32,16,5,22,33,12,83,36,94,59,51,24,79,50,87,86,44,9,36,48,25,27,36,54,29,6,48,5,1,45,27,31,29,42,42,56,45,67,25,87,39,44,30,48,45,10,28,44,52,15,31,10,7,56,31,15,40,1,40,19,41,59,11,35,89,58,15,94,66,11,3,36,2,44,11,36,28,39,47,89,37,82,19,18,18,28,0,5,0,8,0,60,0,0,0,27,0,78,0,87,18,0,0,58,0,0,0,7,0,0,0,0])
        
        g17=np.array([38,21,21,9,56,12,60,74,80,26,72,24,10,17,27,21,57,40,38,35,1,16,12,38,53,51,34,21,85,8,82,37,21,85,69,8,42,28,36,53,75,40,18,7,19,71,74,96,49,34,31,62,97,57,49,7,47,39,43,52,42,82,93,16,44,45,3,19,30,15,57,19,2,11,18,37,34,43,1,29,82,93,16,44,45,3,19,30,15,57,19,2,11,18,37,34,75,1,13,36,41,16,82,23,3,26,39,14,12,29,79,11,76,59,17,47,63,55,34,6,3,73,85,40,4,48,30,37,49,23,10,5,45,34,19,49,21,24,24,14,75,32,30,6,34,90,24,39,7,21,58,11,46,52,56,6,46,16,81,54,52,76,84,25,76,18,11,5,26,15,83,38,75,1,13,36,41,16,82,32,3,26,39,9,12,29,79,11,76,59,17,191])

        g_init1=np.array([38,51,0,6,2,0,16,44,45,3,19,30,15,57,19,2,11,18,37,34,21,21,9,56,12,60,74,80,26,72,24,10,17,27,21,57,40,38,35,1,16,12,38,53,51,34,21,85,8,82,37,21,85,69,8,42,28,36,53,75,40,18,7,19,71,74,96,49,34,31,62,97,57,49,7,47,39,19,49,21,24,24,14,75,32,30,6,34,90,24,39,7,21,58,11,46,52,56,6,46,16,81,54,52,76,84,25,76,18,11,5,26,15,83,38,75,1,13,36,41,16,82,32,3,26,39,9,12,29,79,11,76,59,17])
        g_init2=np.array([38,21,21,9,56,12,60,74,80,26,72,24,10,17,27,21,57,40,38,35,1,16,12,38,53,51,34,21,85,8,82,37,21,85,69,8,42,28,36,53,75,40,18,7,19,71,74,96,49,34,31,62,97,57,49,7,47,39,51,52,42,82,93,16,44,45,3,19,30,15,57,19,2,11,18,37,34,19,49,21,24,24,14,75,32,30,6,34,90,24,39,7,21,58,11,46,52,56,6,46,16,81,54,52,76,84,25,76,18,11,5,26,15,83,38,75,1,13,36,41,16,82,32,3,26,39,9,12,29,79,11,76,59,17])
        g18_m=np.array([20 ,21 ,78 ,62 ,92 ,3 ,82 ,96 ,7 ,45 ,70 ,96 ,73 ,30 ,39 ,16 ,81 ,58 ,95 ,19 ,1 ,91 ,91 ,38 ,49 ,80 ,34 ,21 ,85 ,8 ,6 ,97 ,21 ,85 ,83 ,8 ,95 ,96 ,17 ,1 ,91 ,91 ,38 ,5 ,80 ,34 ,21 ,85 ,8 ,6 ,97 ,21 ,85 ,31 ,8 ,95 ,96 ,17 ,53 ,75 ,40 ,1 ,38 ,19 ,18 ,46 ,96 ,49 ,18 ,31 ,62 ,39 ,57 ,49 ,7 ,21 ,9 ,19 ,21 ,65 ,9 ,36 ,15 ,18 ,3 ,35 ,48 ,17 ,29 ,66 ,14 ,39 ,28 ,14 ,29 ,38 ,50 ,11 ,90 ,41 ,37 ,15 ,91 ,11 ,27 ,53 ,9 ,28 ,11 ,10 ,13 ,16 ,83 ,49 ,0 ,17 ,31 ,24 ,16 ,31 ,48 ,37 ,48 ,0 ,15 ,100 ,11 ,22 ,16 ,42 ,44 ,32 ,13 ,26 ,1 ,91 ,91 ,38 ,5 ,80 ,34 ,21 ,85 ,8 ,82 ,97 ,21 ,85 ,31 ,8 ,42 ,96 ,66])
        g19_m=np.array([79,53,81,30,51,1,77,4,6,51,19,50,94,63,51,35,31,4,34,42,19,45,17,4,44,48,6,51,6,6,51,73,44,38,16,15,5,42,37,19,45,17,18,44,48,6,51,6,6,51,73,44,38,16,15,5,42,37,51,21,6,37,3,38,37,28,37,20,32,40,8,22,4,24,20,24,26,1,10,16,35,51,40,45,10,11,88,33,19,12,30,29,43,36,43,13,51,21,6,70,3,38,37,28,37,20,32,40,8,10,4,94,79,24,26,20,42,35,47,24,2,5,21,58,12,37,26,8,22,41,58,51,22,0,17,42,35,23,18,2,5,21,46,6,37,26,8,22,41,24,15,22,0,153])
        g22_m=np.array([20,51,90,6,23,1,40,13,17,23,62,38,74,17,36,22,33,58,50,18,19,34,2,11,23,32,68,7,18,27,44,14,21,22,99,20,45,3,17,53,12,15,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,1,26,31,18,38,18,4,21,44,6,49,26,2,31,3,22,4,15,25,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,1,26,31,18,38,18,49,21,44,6,49,26,2,31,3,22,4,15,25,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43])
        g21_m=np.array([81,21,72,81,41,52,35,94,68,0,52,86,96,86,97,11,100,79,29,73,19,9,21,89,16,20,67,66,0,15,61,15,29,76,3,27,29,99,57,19,9,21,89,16,20,67,66,0,15,61,15,29,76,3,27,29,99,57,51,36,22,23,32,40,92,70,23,38,78,49,17,83,53,33,24,30,57,53,33,4,50,67,60,31,38,30,38,62,10,39,37,43,10,14,37,78,0,29,50,28,50,68,45,14,14,14,14,50,34,35,35,98,22,40,71,74,23,4,50,51,48,30,38,30,5,26,51,39,37,85,10,14,37,51,53,33,4,50,67,60,31,38,30,38,62,10,39,37,43,10,14,37,78,153])
        g23=np.array([814,21,72,81,41,52,36,94,68,92,52,2,52,84,97,83,100,37,29,73,19,9,21,89,90,8,67,64,0,15,61,15,29,76,3,27,29,53,57,51,36,22,23,32,78,92,70,23,38,80,49,52,83,53,27,24,30,57,53,27,4,50,67,60,31,38,70,32,62,10,39,37,43,10,44,37,78,0,29,50,28,50,11,45,14,14,63,14,26,65,35,35,98,45,40,97,18,29,50,28,50,48,45,14,14,63,88,26,84,35,35,98,71,40,71,18,64,50,28,50,48,45,14,14,63,14,26,84,35,86,98,71,40,71,51,36,22,23,32,78,92,70,23,38,80,49,17,83,53,27,24,30,57,153])
        g24=np.array([814,21,72,81,41,53,36,94,68,14,52,2,52,84,97,75,100,63,29,73,19,9,21,89,90,8,67,66,0,15,61,15,29,76,40,27,29,70,57,51,36,22,23,32,78,92,70,23,15,33,49,52,83,48,27,24,30,38,53,33,4,50,67,60,84,38,30,38,62,10,39,37,43,10,14,92,78,0,29,50,28,1,11,45,14,14,63,75,26,65,35,35,98,45,40,97,18,34,50,28,77,48,45,14,24,63,88,26,84,35,35,98,71,40,71,18,34,14,28,77,48,45,14,24,63,88,26,84,35,35,98,71,40,71,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,134])

        g23=np.array([81,21,72,81,41,52,35,94,68,0,52,86,96,86,97,11,100,79,29,73,19,9,21,89,16,20,67,66,0,15,61,15,29,76,3,27,29,99,57,19,9,21,89,16,20,67,66,0,15,61,15,29,76,3,27,29,99,57,51,36,22,23,32,40,92,70,23,38,78,49,17,83,53,33,24,30,57,53,33,4,50,67,60,31,38,30,38,62,10,39,37,43,10,14,37,78,0,29,50,28,50,68,45,14,14,14,14,50,34,35,35,98,22,40,71,74,23,4,50,51,48,30,38,30,5,26,51,39,37,85,10,14,37,51,53,33,4,50,67,60,31,38,30,38,62,10,39,37,43,10,14,37,78,153])
        g22_m=np.array([20,51,90,6,23,1,40,13,17,23,62,38,74,17,36,22,33,58,50,18,19,34,2,11,23,32,68,7,18,27,44,14,21,22,99,20,45,3,17,53,12,15,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,1,26,31,18,38,18,4,21,44,6,49,26,2,31,3,22,4,15,25,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,1,26,31,18,38,18,49,21,44,6,49,26,2,31,3,22,4,15,25,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43,53,12,26,48,24,20,52,14,47,38,16,18,16,81,16,4,10,14,43])
        gw100=np.array([20,51,90,6,23,1,40,13,17,89,62,38,74,17,36,22,61,65,90,18,19,34,10,11,23,16,68,7,18,27,63,14,99,22,34,11,45,3,17,53,12,15,48,56,20,52,14,47,38,16,18,16,81,16,4,7,14,43,19,34,10,43,23,16,68,7,18,27,63,14,99,22,34,11,45,3,17,53,33,4,50,51,48,10,15,30,5,26,10,39,37,43,20,94,37,51,1,26,31,18,38,58,69,21,44,6,22,26,2,31,3,22,4,15,25,53,12,15,48,24,20,52,14,47,38,3,18,16,81,16,4,10,14,43])
        gw1_2=np.array([81,21,72,81,41,52,37,94,68,0,52,86,61,16,97,11,10,63,47,73,49,36,64,23,90,90,92,70,23,92,10,4,67,83,78,85,24,80,53,19,9,4,48,93,49,67,66,0,15,55,15,29,76,3,27,29,99,47,53,33,63,50,43,60,24,38,30,53,62,10,78,37,43,47,14,88,35,0,29,50,28,22,51,45,58,14,81,11,50,34,81,35,98,27,50,59,19,9,4,48,93,49,67,10,0,15,55,15,29,76,3,27,29,99,47,53,33,63,50,43,60,24,38,30,53,62,10,78,37,43,47,14,88,35,49,36,22,23,41,90,92,70,23,79,71,78,17,83,78,33,24,64,37])
        Af2=np.array([64,53,79,39,4,87,29,92,71,50,30,31,27,40,40,55,84,45,37,25,35,13,44,17,18,26,42,19,42,33,34,53,1,21,35,8,40,8,3,19,13,10,49,33,39,33,10,34,22,22,1,95,5,43,45,9,53,11,21,42,81,25,1,37,37,31,25,26,28,31,14,27,33,12,20,27,7,21,42,45,25,1,37,37,31,25,26,28,31,14,27,33,12,20,27,12,0,6,14,52,52,42,6,35,11,17,8,27,29,43,32,39,24,24,9,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,115])
        Af3=np.array([25,53,79,39,4,87,29,92,71,50,30,31,27,40,40,55,84,45,37,25,35,24,7,40,13,3,13,4,27,6,37,41,22,32,28,33,48,30,33,19,13,10,49,33,39,33,10,34,22,22,1,95,5,43,45,9,33,11,21,42,81,25,1,37,59,31,25,26,28,31,14,27,33,47,20,27,7,21,42,45,25,1,37,37,31,25,26,28,31,14,27,33,12,20,27,12,21,42,81,29,1,37,37,31,25,26,28,31,14,27,33,12,20,27,7,0,69,38,0,0,0,0,0,0,0,0,0,0,0,0,0,79,0,0,31,24,7,40,13,3,13,4,27,6,37,41,22,32,28,33,48,30,33,153])
        
        Af4=np.array([69,53,79,39,4,87,5,92,71,50,30,31,27,40,40,55,84,45,37,25,35,24,7,40,72,3,13,4,27,6,37,41,22,32,28,33,48,30,33,19,9,10,49,33,39,33,10,34,22,22,1,95,5,43,45,9,33,89,21,42,81,25,1,37,59,31,25,26,28,31,14,71,33,47,20,27,7,0,69,38,0,0,0,0,0,0,0,0,0,0,0,0,0,79,0,0,35,24,7,40,13,3,13,4,27,6,37,41,22,32,28,33,48,30,33,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,115,34.68204989])
        Af5=np.array([25,53,79,39,4,87,29,92,71,50,30,31,27,40,40,55,84,45,37,25,35,24,7,94,89,3,13,4,27,6,31,41,22,32,28,33,48,30,33,19,15,10,5,33,39,33,10,34,22,22,1,95,5,43,72,9,33,11,21,42,81,25,1,37,59,31,25,26,28,31,14,27,33,47,20,27,7,21,42,81,29,1,37,37,31,25,26,28,31,14,27,33,12,41,27,7,21,42,81,29,1,37,37,31,25,26,28,31,14,27,33,12,41,27,70,0,69,38,0,0,0,0,0,0,0,0,0,0,0,0,0,79,0,0,35,24,7,40,13,3,13,4,27,6,37,41,73,32,28,33,48,22,33,153])
        
        pop=np.array([np.zeros(self.dim+1)]*self.pop_s)
        solo=np.zeros(self.dim+1)
        var=np.zeros(self.dim)
        g10=[[]]
        #g10=generateFeasibleIndividuals(all_feasible_phases_at_BNF,interstages_list,phase_block_size,max_n_vars,population_size=self.pop_s,lower_bound=0, uper_bound=100)
        for p in range(0,self.pop_s):
            #np.random.seed()
            #########  general optimization ###############
            if p==0:
                g10[0]=Af2   
            elif p==1:
                g10[0]=Af4
            elif p==2:
                g10[0]=Af5
            elif p==3:
                g10[0]=Af3
            elif p<30:

                    g10[0]=initial_pop[p][:-1]

            else:
                try:
                    g10=generateFeasibleIndividuals(all_feasible_phases_at_BNF,interstages_list,inter_green_time_matrix,phase_block_size,max_n_vars,population_size=1,lower_bound=0, uper_bound=100)
                except Exception:
                    g10=[np.array([90,22,59,53,74,88,2,68,13,79,36,99,64,67,40,59,56,95,13,9,19,18,42,25,0,22,7,36,22,40,2,12,47,42,22,35,3,23,31,7,5,1,49,24,39,26,14,33,28,37,36,23,31,26,10,21,22,20,53,36,1,13,46,34,40,35,9,43,48,8,39,29,13,15,29,40,40,15,39,24,19,34,32,25,34,6,7,31,44,22,9,52,20,51,20,10,45,42,30,2,38,29,19,42,34,43,20,15,10,41,21,27,10,30,1,0,17,25,43,11,4,20,24,7,32,32,2,32,26,22,35,20,35,36])]
            # if p==0:
            #     g10=[g23]
            # if p==1:
            #     g10=[g22_m]
            # if p==2:
            #     g10=[gw100]
            # if p==3:
            #     g10=[gw1_2]
            # if p==1:
            #     g10=[gw25]
                
            # if p==2:
            #     g10=[gw1_2_b]
            
            # if p==331:
            #     g10[0]=g22_m
            # if p==332:
            #     g10[0]=g21_m
            # if p==333:
            #     g10[0]=g23
            # if p==334:
            #     g10[0]=g24
            #np.array([3,51,36,22,23,44,40,92,70,23,40,87,49,17,51,53,33,24,9,9,53,33,4,50,67,48,31,38,30,95,62,10,39,37,43,10,14,37,78,1,29,50,0,50,3,45,14,2,14,14,24,34,30,35,98,22,88,71,21,36,2,42,52,36,13,68,0,52,86,96,86,97,96,100,79,6,0,18,9,21,89,16,20,81,35,0,15,9,15,29,76,3,27,29,17,7,74,0,2,0,2,0,2,38,30,5,26,51,39,37,85,10,14,37,51,51,36,22,23,44,40,92,70,23,40,87,49,43,51,53,33,24,2,10,21,36,81,41,52,35,13,68,0,52,86,50,86,97,96,25,79,26,35])

            # if p==1:
            #     g10[0]=np.array([86,21,36,81,41,52,35,13,68,0,52,86,96,86,97,96,100,79,29,35,19,9,21,89,16,20,81,35,0,15,9,15,29,76,3,27,29,17,7,51,36,22,23,44,40,92,70,23,40,87,49,17,51,53,33,24,9,9,53,33,4,50,67,48,31,38,30,95,62,10,39,37,43,10,14,37,78,0,29,50,0,50,3,45,14,2,14,14,24,34,30,35,98,22,88,71,74,33,4,50,51,48,10,38,30,5,26,51,39,37,85,10,14,37,51,51,36,22,23,44,40,92,70,23,40,87,49,43,51,53,33,24,2,10,21,36,81,41,52,35,13,68,0,52,86,50,86,97,96,25,79,26,35,153])

            
            # elif p<len(initial_pop_2)+len(initial_pop_1):
            #     g10[0]=initial_pop_2[p-len(initial_pop_1)]
            
            # elif p<len(initial_pop_3)+len(initial_pop_2)+len(initial_pop_1):
            #     g10[0]=initial_pop_3[p-len(initial_pop_1)-len(initial_pop_1)]

            # if p==0:
            #     g10[0]=g17[:154]
            # if p==1:
            #     g10[0]=g_init1
            # if p==2:
            #     g10[0]=g_init2
            
            print(p)
            # for i in self.integers[0]:
            #     var[i]=np.random.randint(self.var_bound[i][0],\
            #             self.var_bound[i][1]+1)  
            #     solo[i]=var[i].copy()
            # for i in self.reals[0]:
            #     var[i]=self.var_bound[i][0]+np.random.random()*\
            #     (self.var_bound[i][1]-self.var_bound[i][0])    
            #     solo[i]=var[i].copy()
            if len(g10[0])>153:
                g10[0]=g10[0][:153]
             
            var=np.append(g10[0],np.zeros(max_n_vars-len(g10[0])))
            var[-1]=int(len(g10[0]))
            #print(var[-1])

            ##########  parameter optimization ###############
            # Aineq=np.arrayAineq=np.array([[0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0,0,0,0],
            #     [0,0,0,0,0,-1,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0],
            #     [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-1,1],
            #     [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,-1,1,0,0,0,0],                            
            #     [0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0,0,0],
            #     [0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0,0],
            #     [0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0,0],
            #     [0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0,0],
            #     [0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0,0,0],
            #     [0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1,0],
            #     [0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,-1],
            #     [0,0,-1,0,0,0,0,0,1,1,0,1,0,1,0,1,0,0,1,0,0,0,0,0,0,0],
            #     [0,0,1,0,0,0,0,0,-1,-1,0,-1,0,-1,0,-1,0,0,-1,0,0,0,0,0,0,0],
            #     [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,1,1,0,0,0,0,0,0,0,1,0,0],
            #     [0,0,1,0,0,0,0,0,0,0,0,0,0,0,-1,-1,0,0,0,0,0,0,0,-1,0,0],
            #     [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,1,1,0,1,0,1,0],
            #     [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,1,1,0,1,0,0,1],
            #     [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,0,0,1,1,0,1,0],
            #     [0,0,-1,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,0,0,0,1,1,0,0,1]])
                
            
            # Bineq=np.array([0,0,0,0,0,0,0,0,0,0,0,58,-58,41,-41,58,58,61,61])
            
            # check=0
            
 
            # while check==0:
            #     x=np.zeros(self.dim)
            #     for i in range(self.dim):
            #         if i<=15:
            #             if 4<i<=15 and not(i==6 or i==7 or i==12 or i==15):
            #                 x[i]=np.random.randint(self.var_bound[i][0],9)
            #             else: 
            #                 x[i]=np.random.randint(self.var_bound[i][0],self.var_bound[i][1]+1)
            #         elif i==16:
            #             x[i]=x[i-11]
                    
            #         elif i==23:
            #             x[i]=x[2]-x[14]-x[15]-41
                    
            #         elif i==18:
            #             x[i]=x[2]-x[8]-x[9]-x[11]-x[13]-x[15]-58
                    
            #         elif i==21:
            #             x[i]=np.random.randint(self.var_bound[i][0],x[i-1]+1)
                    
            #         elif i==25:
            #             x[i]=np.random.randint(self.var_bound[i][0],x[i-1]+1)
                    
                    
            #         else:
            #             x[i]=np.random.randint(x[i-11],self.var_bound[i][1]+1)
            #     #zzz=Aineq.dot(x)+Bineq
            #     if max(Aineq.dot(x)+Bineq)<=0:
            #         check=1
            # if p==0:
            #     x=np.array([0,0,110,0,0,5,1,1,5,2,5,6,1,2,2,1,5,1,36,5,8,7,9,66,16,14])
            # var=x            
            # print(p)
            
            ######################################################################
            
            # general
            solo[0:-1]=var.copy()
            if p<-1:#len(initial_pop) and  not(p>299 and p<310):
                obj=initial_pop[p][-1]
                print(obj)
            else:
                try:
                    obj=self.sim(var[:int(var[-1])])
    
                except Exception:
                    obj=9999
            solo[self.dim]=obj
            pop[p]=solo.copy()
            
            # # parameters
            # #obj=self.sim(var)
            # solo[0:-1]=var.copy()
            # try:
            #     obj=self.sim(var)
    
            # except Exception:
            #     obj=9999   
            # solo[self.dim]=obj
            # pop[p]=solo.copy()
            

        #############################################################

        #############################################################
        # Report
        self.report=[]
        self.test_obj=obj
        self.best_variable=var.copy()
        self.best_function=obj
        ##############################################################   
                        
        t=1
        counter=0
        while t<=self.iterate:
            
            if self.progress_bar==True:
                self.progress(t,self.iterate,status="GA is running...")
            #############################################################
            #Sort
            pop = pop[pop[:,self.dim].argsort()]

                
            
            if pop[0,self.dim]<self.best_function:
                counter=0
                self.best_function=pop[0,self.dim].copy()
                self.best_variable=pop[0,: self.dim].copy()
            else:
                counter+=1
            #############################################################
            # Report
            self.best_in_each_iteration_np[0:-1,t-1]=self.best_variable
            self.best_in_each_iteration_np[-1,t-1]=self.best_function
            self.report.append(pop[0,self.dim])
            
            ##############################################################         
            # Normalizing objective function 
            
            normobj=np.zeros(self.pop_s)
            
            minobj=pop[0,self.dim]
            if minobj<0:
                normobj=pop[:,self.dim]+abs(minobj)
                
            else:
                normobj=pop[:,self.dim].copy()
    
            maxnorm=np.amax(normobj)
            normobj=maxnorm-normobj+1

            #############################################################        
            # Calculate probability
            
            sum_normobj=np.sum(normobj)
            prob=np.zeros(self.pop_s)
            prob=normobj/sum_normobj
            cumprob=np.cumsum(prob)
  
            #############################################################        
            # Select parents
            par=np.array([np.zeros(self.dim+1)]*self.par_s)
            
            for k in range(0,self.num_elit):
                par[k]=pop[k].copy()
            for k in range(self.num_elit,self.par_s):
                index=np.searchsorted(cumprob,np.random.random())
                par[k]=pop[index].copy()
            
            # k=0
            # g=0
            # while k<self.num_elit:
            #     if k==0:
            #         par[k]=pop[g].copy()
            #         k+=1
            #     elif abs(pop[g][-1]-pop[g-1][-1])>0.0001:
            #         par[k]=pop[k].copy()
            #         k+=1
            #     g+=1
                
                
            # for k in range(self.num_elit,self.par_s):
            #     index=np.searchsorted(cumprob,np.random.random())
            #     par[k]=pop[index].copy()
            
            ef_par_list=np.array([False]*self.par_s)
            par_count=0
            while par_count==0:
                for k in range(0,self.par_s):
                    if np.random.random()<=self.prob_cross:
                        ef_par_list[k]=True
                        par_count+=1
                 
            ef_par=par[ef_par_list].copy()
    
            #############################################################  
            #New generation
            
            # #regular optimization
            ########################################
            pop=np.array([np.zeros(self.dim+1)]*self.pop_s)
            
            for k in range(0,self.par_s):
                print(k)
                pop[k]=par[k].copy()
            for k in range(self.par_s, self.pop_s, 2):
                # np.random.seed()
                r1=np.random.randint(0,par_count)
                r2=np.random.randint(0,par_count)
                pvar1=ef_par[r1,: self.dim].copy()
                pvar2=ef_par[r2,: self.dim].copy()
                
                ch=self.cross(pvar1,pvar2,self.c_type,phase_block_size)
                ch1=ch[0].copy()
                ch2=ch[1].copy()
                
                ch1=self.mut(ch1)
                ch2=self.mutmidle(ch2,pvar1,pvar2)               
                solo[: self.dim]=ch1.copy()                
            
            
            ####################################
                print(k)
                try:
                    obj=self.sim(ch1[:int(ch1[-1])])
                except Exception:
                      obj=9999
                solo[self.dim]=obj
                pop[k]=solo.copy()                
                solo[: self.dim]=ch2.copy()                
                #np.random.seed()
                print(k+1)
                try:
                    obj=self.sim(ch2[:int(ch2[-1])])
                except Exception:
                    obj=9999
                
                solo[self.dim]=obj
                pop[k+1]=solo.copy()
                # np.random.seed()
                
                
            # #parameters optimization
            # #####################################
            # #New generation
            # pop=np.array([np.zeros(self.dim+1)]*self.pop_s)
           
            # for k in range(0,self.par_s):
            #     print(k)
            #     pop[k]=par[k].copy()
                
            # for k in range(self.par_s, self.pop_s, 2):
            #     r1=np.random.randint(0,par_count)
            #     r2=np.random.randint(0,par_count)
                
                
                
            #     pvar1=ef_par[r1,: self.dim].copy()
            #     pvar2=ef_par[r2,: self.dim].copy()
                
            #     ch=self.cross(pvar1,pvar2,self.c_type,0)
            #     ch1=ch[0].copy()
            #     ch2=ch[1].copy()
                
            #     ch1=self.mut(ch1)
            #     ch2=self.mutmidle(ch2,pvar1,pvar2)
            #     print(k)
            #     solo[: self.dim]=ch1.copy()                
            #     obj=self.sim(ch1)
            #     solo[self.dim]=obj
            #     pop[k]=solo.copy()
            #     print(k+1)
            #     solo[: self.dim]=ch2.copy()                
            #     obj=self.sim(ch2)               
            #     solo[self.dim]=obj
            #     pop[k+1]=solo.copy()
                
                
                
        #stop############################################################       
            t+=1
            if counter > self.mniwi:
                pop = pop[pop[:,self.dim].argsort()]
                if pop[0,self.dim]>=self.best_function:
                    t=self.iterate
                    if self.progress_bar==True:
                        self.progress(t,self.iterate,status="GA is running...")
                    time.sleep(2)
                    t+=1
                    self.stop_mniwi=True
            
            
            
            # del self
            
            # gc.collect()    
        #############################################################
        #Sort
        pop = pop[pop[:,self.dim].argsort()]
        
        if pop[0,self.dim]<self.best_function:
                
            self.best_function=pop[0,self.dim].copy()
            self.best_variable=pop[0,: self.dim].copy()
            
        self.best_in_each_iteration_np[0:-1,-1]=self.best_variable
        self.best_in_each_iteration_np[-1,-1]=self.best_function
        #############################################################
        # Report
        self.end_time=time.time()
        self.total_time=self.end_time-self.start_time
        self.report.append(pop[0,self.dim])
        
        
 
        
        self.output_dict={'variable': self.best_variable, 'function':\
                          self.best_function}
        if self.progress_bar==True:
            show=' '*100
            sys.stdout.write('\r%s' % (show))
        sys.stdout.write('\r The best solution found:\n %s' % (self.best_variable))
        sys.stdout.write('\n\n Objective function:\n %s\n' % (self.best_function))
        sys.stdout.flush() 
        re=np.array(self.report)
        if self.convergence_curve==True:
            plt.plot(re)
            plt.xlabel('Iteration')
            plt.ylabel('Objective function')
            plt.title('Genetic Algorithm')
            plt.show()
        
        if self.stop_mniwi==True:
            sys.stdout.write('\nWarning: GA is terminated due to the'+\
                             ' maximum number of iterations without improvement was met!')
##############################################################################         
##############################################################################         
    def cross(self,x,y,c_type,phase_block_size):
         
        ofs1=x.copy()
        ofs2=y.copy()
        

        if c_type=='one_point':
            ran=np.random.randint(0,self.dim)
            # signal plan
            #ran-=ran%phase_block_size-1
            
            for i in range(0,ran):
                ofs1[i]=y[i].copy()
                ofs2[i]=x[i].copy()
                
        
        # if c_type=='one_point':
        #     len_x=int(x[-1].copy())
        #     len_y=int(y[-1].copy())
        #     ranx=np.random.randint(0,x[-1])
        #     ranx-=ranx%phase_block_size-1
            
        #     rany=np.random.randint(0,y[-1])
        #     rany-=rany%phase_block_size-1
            
        #     x1=np.zeros(self.dim)
        #     y1=np.zeros(self.dim)
            
        #     x1[:ranx]=x[:ranx].copy()
        #     y1[:rany]=y[:rany].copy()

            
        #     if (len_y-rany)+ranx<self.dim:
        #         x1[ranx:(ranx+len_y-rany)]=y[rany:len_y].copy()
        #         x1[-1]=ranx+len_y-rany
        #     else:
        #         x1[ranx:self.dim-1]=y[rany:rany+(self.dim-1-ranx)]
        #         x1[-1]=self.dim-1
                
            
        #     if (len_x-ranx)+rany<self.dim:
        #         y1[rany:(rany+len_x-ranx)]=x[ranx:len_x].copy()
        #         y1[-1]=rany+len_x-ranx
        #     else:
        #         y1[rany:self.dim-1]=x[ranx:ranx+(self.dim-1-rany)]
        #         y1[-1]=self.dim-1
            
            
        #     # for i in range(0,ran):
        #     #     ofs1[i]=y[i].copy()
        #     #     ofs2[i]=x[i].copy()
  
        # if c_type=='two_point':
                
        #     ran1=np.random.randint(0,self.dim-26)
        #     ran1-=ran1%phase_block_size-1
        #     ran2=np.random.randint(ran1+phase_block_size,self.dim)
        #     ran2-=ran2%phase_block_size-1
        #     for i in range(ran1,ran2):
        #         ofs1[i]=y[i].copy()
        #         ofs2[i]=x[i].copy()
        
        # if c_type=='two_point':
        #     cross_len=min(x[-1],y[-1])    
        #     ran1=np.random.randint(0,cross_len-phase_block_size-10)
        #     ran1-=ran1%phase_block_size-1
        #     if ran1+phase_block_size >= cross_len:
        #         x=1
        #     ran2=np.random.randint(ran1+phase_block_size,cross_len)
        #     ran2-=ran2%phase_block_size-1
        #     for i in range(ran1,ran2):
        #         ofs1[i]=y[i].copy()
        #         ofs2[i]=x[i].copy()
        
        if c_type=='two_point':
            len_x=int(x[-1])
            len_y=int(y[-1])
            
            ran1_x=np.random.randint(0,len_x-1)
            ran1_x-=ran1_x%phase_block_size-1

            ran2_x=np.random.randint(ran1_x+phase_block_size,len_x+1)
            ran2_x-=ran2_x%phase_block_size-1
            
            ran1_y=np.random.randint(0,len_y-1)
            ran1_y-=ran1_y%phase_block_size-1
            
            ran2_y=np.random.randint(ran1_y+phase_block_size,len_y+1)
            ran2_y-=ran2_y%phase_block_size-1
            
            x_1=x[:ran1_x]
            x_2=x[ran1_x:ran2_x]
            x_3=x[ran2_x:len_x]
            
            y_1=y[:ran1_y]
            y_2=y[ran1_y:ran2_y]
            y_3=y[ran2_y:len_y]
            
            # print([0,ran1_x,ran2_x,len_x])
            # print([0,ran1_y,ran2_y,len_y])
            if len(x_1)+len(y_2)+len(x_3)<=self.dim-1: #self.dim
                x_temp=x_1.copy()
                x_temp=np.append(x_temp,y_2.copy())
                x_temp=np.append(x_temp,x_3.copy())
                ofs1=np.append(x_temp,np.zeros(self.dim-len(x_temp))) #self.dim
                ofs1[-1]=len(x_temp)
                
            else:
                len_y2_new=(self.dim-1)-(len(x_1)+len(x_3)) #self.dim
                y_2_new=y_2[:len_y2_new] 
                x_temp=x_1.copy()
                x_temp=np.append(x_temp,y_2_new.copy())
                x_temp=np.append(x_temp,x_3.copy())
                ofs1=np.append(x_temp,np.zeros(self.dim-len(x_temp))) #self.dim
                ofs1[-1]=len(x_temp)
                
            if len(y_1)+len(x_2)+len(y_3)<=self.dim-1: #self.dim
                y_temp=y_1.copy()
                y_temp=np.append(y_temp,x_2.copy())
                y_temp=np.append(y_temp,y_3.copy())
                ofs2=np.append(y_temp,np.zeros(self.dim-len(y_temp))) #self.dim
                ofs2[-1]=len(y_temp)
                
            else:
                len_x2_new=(self.dim-1)-(len(y_1)+len(y_3)) #self.dim
                x_2_new=x_2[:len_x2_new].copy()
                y_temp=y_1.copy()
                y_temp=np.append(y_temp,x_2_new.copy())
                y_temp=np.append(y_temp,y_3.copy())
                ofs2=np.append(y_temp,np.zeros(self.dim-len(y_temp))) #self.dim
                ofs2[-1]=len(y_temp)
        if c_type=='uniform':
                
            for i in range(0, self.dim):
                ran=np.random.random()
                if ran <0.5:
                    ofs1[i]=y[i].copy()
                    ofs2[i]=x[i].copy() 
                   
        return np.array([ofs1,ofs2])
###############################################################################  
    
    def mut(self,x):
        
        
        # # parameters optimization
        # for i in self.integers[0]:
        #     ran=np.random.random()
        #     if ran < self.prob_mut:
                
        #         x[i]=np.random.randint(self.var_bound[i][0],\
        #           self.var_bound[i][1]+1)
        ############################################################
        # general optimization
        
        for i in range(0,int(x[-1])):
            ran=np.random.random()
            if ran < self.prob_mut:
                
                x[i]=np.random.randint(self.var_bound[i][0],\
                  self.var_bound[i][1]+1) 
                    
        

        for i in self.reals[0]:                
            ran=np.random.random()
            if ran < self.prob_mut:   

                x[i]=self.var_bound[i][0]+np.random.random()*\
                (self.var_bound[i][1]-self.var_bound[i][0])    
            
        return x
###############################################################################
    def mutmidle(self, x, p1, p2):
        # # parameters optimization
        # for i in self.integers[0]:
        #     ran=np.random.random()
        #     if ran < self.prob_mut:
        #         if p1[i]<p2[i]:
        #             x[i]=np.random.randint(p1[i],p2[i])
        #         elif p1[i]>p2[i]:
        #             x[i]=np.random.randint(p2[i],p1[i])
        #         else:
        #             x[i]=np.random.randint(self.var_bound[i][0],\
        #           self.var_bound[i][1]+1)
        ############################################################
        # general optimization
        for i in range(0,int(x[-1])):  
            ran=np.random.random()
            if ran < self.prob_mut:
                if p1[i]<p2[i]:
                    x[i]=np.random.randint(p1[i],p2[i])
                elif p1[i]>p2[i]:
                    x[i]=np.random.randint(p2[i],p1[i])
                else:
                    x[i]=np.random.randint(self.var_bound[i][0],\
                  self.var_bound[i][1]+1)   
                        
        for i in self.reals[0]:                
            ran=np.random.random()
            if ran < self.prob_mut:   
                if p1[i]<p2[i]:
                    x[i]=p1[i]+np.random.random()*(p2[i]-p1[i])  
                elif p1[i]>p2[i]:
                    x[i]=p2[i]+np.random.random()*(p1[i]-p2[i])
                else:
                    x[i]=self.var_bound[i][0]+np.random.random()*\
                (self.var_bound[i][1]-self.var_bound[i][0]) 
        return x
###############################################################################     
    def evaluate(self):
        return self.f(self.temp)
###############################################################################    
    def sim(self,X):
        self.temp=X.copy()
        obj=None
        try:
            obj=func_timeout(self.funtimeout,self.evaluate)
        except FunctionTimedOut:
            print("given function is not applicable")
            obj=9999
        # assert (obj!=None), "After "+str(self.funtimeout)+" seconds delay "+\
        #         "func_timeout: the given function does not provide any output"
        
        return obj

###############################################################################
    def progress(self, count, total, status=''):
        bar_len = 50
        filled_len = int(round(bar_len * count / float(total)))

        percents = round(100.0 * count / float(total), 1)
        bar = '|' * filled_len + '_' * (bar_len - filled_len)

  
        sys.stdout.write('\r%s %s%s %s' % (bar, percents, '%', status))
        sys.stdout.flush()
        
        solution=copy.copy(self.best_variable)
        solution=np.append(solution,self.best_function)
        
        self.best_in_each_iteration.append(solution)
        
        a_file = open("Best_indv.txt", "w")
        np.savetxt(a_file, solution)
        a_file.close()
        

###############################################################################            
###############################################################################
            
            
            