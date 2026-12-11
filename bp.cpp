/* 046267 Computer Architecture - HW #1                                 */
/* This file should hold your implementation of the predictor simulator */

#include "bp_api.h"
#include "BranchPredictor.h"
#include <memory>

static std::unique_ptr<BranchPredictor> predictor; 

int BP_init(unsigned btbSize, unsigned historySize, unsigned tagSize, unsigned fsmState,
			bool isGlobalHist, bool isGlobalTable, int Shared){

	try {
		predictor.reset(new BranchPredictor(btbSize, tagSize, historySize, fsmState, isGlobalHist, isGlobalTable, Shared));
	}
	catch (...) {
		return -1;
	}

	return 0;
}

bool BP_predict(uint32_t pc, uint32_t *dst){
	return predictor->predict(pc, dst);
}

void BP_update(uint32_t pc, uint32_t targetPc, bool taken, uint32_t pred_dst){

	predictor->update(pc, targetPc, taken, pred_dst);
}

void BP_GetStats(SIM_stats *curStats){
	predictor->getStats(curStats);
}

