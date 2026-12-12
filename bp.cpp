/* 046267 Computer Architecture - HW #1                                 */
/* This file should hold your implementation of the predictor simulator */

#include "bp_api.h"
#include <memory>

#include <cstdint>
#include <vector>
#include <cstddef>
#include "bp_api.h"

#define TAKEN true
#define NOT_TAKEN false

enum ShareType {
    NOT_USING_SHARE = 0,
    SHARE_LSB = 1,
    SHARE_MID = 2
};

// All possible fsm states
enum States {
    SNT = 0,
    WNT = 1,
    WT = 2,
    ST = 3
};

// A single fsm
class FSM {
    States m_state;

public:
    FSM() : m_state(ST) {}
    explicit FSM(States initState) : m_state(initState) {}

    void setState(States state) {
        m_state = state;
    }

    void update(bool isTaken) {
        if (isTaken && m_state < ST)
            m_state = static_cast<States>(m_state + 1);
        else if (!isTaken && m_state > SNT)
            m_state = static_cast<States>(m_state - 1);
    }

    bool shouldTake() {
        return m_state > States::WNT;
    }
};

// A single entry in the branch predictor's BTB
struct BTBEntry {
    uint32_t tag = 0;
    uint32_t target = 0;
    uint32_t history = 0;           // used only when using local history
    bool isInitialized = false;
    std::vector<FSM> stateMachines; // used only when using local tables

    // Called when an entry is being overwritten (whether the original was initialized or not)
    void overwrite(uint32_t tag, uint32_t target, States fsmState) {
        this->tag = tag;
        this->target = target;
        history = 0;
        isInitialized = true;
        
        for (auto &fsm : stateMachines) {
            fsm.setState(fsmState);
        }
        
    }
};

class BranchPredictor {

    // ----------- Static helper functions -----------
    static uint32_t getMaskForNLowestBits(uint32_t n) {
        uint32_t mask = 0;

        if (n > 32) {
            n = 32;
        }

        for (uint32_t i = 0; i < n; ++i) {
            mask = (mask << 1) | 1u;
        }

        return mask;
    }
    static bool predictionWasCorrect(uint32_t pc, uint32_t targetPc, bool taken, uint32_t pred_dst) {
        if ((taken && pred_dst == targetPc) ||
            (!taken && pred_dst == pc + 4)) return true;

        return false;
    }
    // ----------- End of static helper functions -----------

    uint32_t m_tagSize;
    uint32_t m_tagMask;
    uint32_t m_historySize;
    uint32_t m_historyMask;
    States m_fsmInitialState;
    ShareType m_shareType;
    uint32_t m_btbEntryIndexSize;

    bool m_isGlobalHist;
    bool m_isGlobalTables;
    uint32_t m_globalHistory = 0;
    std::vector<FSM> m_globalStateMachines;
    
    std::vector<BTBEntry> m_entries;
    SIM_stats m_stats;

    // ----------- Private helper functions -----------
    uint32_t getTag(uint32_t pc) {
        return (pc >> ( 2 + m_btbEntryIndexSize)) & m_tagMask;;
    }
    BTBEntry* getEntry(uint32_t pc) {
        uint32_t entryIndex = (pc >> 2) & (m_entries.size() - 1);
        return &m_entries[entryIndex];
    }
    FSM* getFsm(uint32_t pc, BTBEntry* entry) {
        uint32_t fsmIndex = m_isGlobalHist ? m_globalHistory : entry->history;

        if (m_isGlobalTables)
        {
            if (m_shareType == SHARE_LSB) {
                fsmIndex ^= (pc >> 2) & m_historyMask;
            }
            else if (m_shareType == SHARE_MID) {
                fsmIndex ^= (pc >> 16) & m_historyMask;
            }
        }

        return m_isGlobalTables ? &m_globalStateMachines[fsmIndex] : &entry->stateMachines[fsmIndex];

    }
    // ----------- End of private helper functions -----------



    // ----------- Size calculation -----------
    uint32_t getBTBEntrySize() {
        return m_tagSize                                                // tag
        + 30                                                           // address size
        + (m_isGlobalHist ? 0 : m_historySize)                          // history register
        + 1                                                             // isInitialized
        + (m_isGlobalTables ? 0 : 2 * (size_t{1} << m_historySize));    // stateMachines
    }
    
    uint32_t getBTBSize() {
        return m_entries.size() * getBTBEntrySize()
        + (m_isGlobalHist ? m_historySize : 0)
        + (m_isGlobalTables ? 2 * (size_t{1} << m_historySize) : 0);
    }
    // ----------- End of size calculation -----------

public:
    BranchPredictor(uint32_t entries, uint32_t tagSize, uint32_t historySize, uint32_t fsmInitialState, bool isGlobalHist, bool isGlobalTables, int shareType) :
    m_tagSize(tagSize),
    m_tagMask(getMaskForNLowestBits(tagSize)),
    m_historySize(historySize),
    m_historyMask(getMaskForNLowestBits(historySize)),
    m_fsmInitialState(static_cast<States>(fsmInitialState)),
    m_shareType(static_cast<ShareType>(shareType)),
    m_btbEntryIndexSize(0),
    m_isGlobalHist(isGlobalHist),
    m_isGlobalTables(isGlobalTables),
    m_entries(entries)
    {
        while ((1u << m_btbEntryIndexSize) < m_entries.size()) m_btbEntryIndexSize++; // calculate log2

        m_stats = {0u, 0u, getBTBSize()};
        size_t fsmTableSize = size_t{1} << historySize;

        if (!m_isGlobalTables) {
            for (auto &entry : m_entries) {
                entry.stateMachines.assign(fsmTableSize, FSM(m_fsmInitialState));
            }
        }
        else {
            m_globalStateMachines.assign(fsmTableSize, FSM(m_fsmInitialState));
        }
    }

    bool predict(uint32_t pc, uint32_t *dst) {
        uint32_t tag = getTag(pc);
        auto entry = getEntry(pc);

        // Check if an entry exists for this pc adress in the btb
        if (!entry->isInitialized || entry->tag != tag) {
            *dst = pc + 4;
            return NOT_TAKEN;
        }

        // Get correct fsm while taking into account isGlobalHist and isGlobalTables
        auto fsm = getFsm(pc, entry);
        
        if (fsm->shouldTake()) {
            *dst = entry->target;
            return TAKEN;
        }
        else {   
            *dst = pc + 4;
            return NOT_TAKEN;
        }
    }

    void update(uint32_t pc, uint32_t targetPc, bool taken, uint32_t pred_dst) {
        uint32_t tag = getTag(pc);
        auto entry = getEntry(pc);

        // Check if an entry exists for this pc adress in the btb. If there is one, overwrite it
        if (!entry->isInitialized || entry->tag != tag) {
            entry->overwrite(tag, targetPc, m_fsmInitialState);
        }

        entry->target = targetPc;
        
        // Get correct fsm while taking into account isGlobalHist and isGlobalTables
        auto fsm = getFsm(pc, entry);

        // Update history
        if (m_isGlobalHist) {
            m_globalHistory =  ((m_globalHistory << 1) | taken) & m_historyMask;
        }
        else entry->history = ((entry->history << 1) | taken) & m_historyMask;

        // update state machine
        fsm->update(taken);

        // update stats
        m_stats.br_num++;
        m_stats.flush_num += !predictionWasCorrect(pc, targetPc, taken, pred_dst);
    }

    void getStats(SIM_stats *curStats) {
        curStats->br_num = m_stats.br_num;
        curStats->flush_num = m_stats.flush_num;
        curStats->size = m_stats.size;
    }
};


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

