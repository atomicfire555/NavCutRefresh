// NavCutRefresh - xNVSE plugin for Fallout: New Vegas 1.4.0.525
//
// Keeps runtime navmesh cuts (the "Obstacle" flag) in sync with objects that are moved after they load.
//
// Why: FalloutNV.exe registers an obstacle with NavMeshObstacleManager when a reference's 3D is set
// (TESObjectREFR vtable 0x1CC -> 0x5702E0) or when a cell attaches (0x5575D0). Moving a reference with
// SetPos / SetAngle / MoveTo / RotateAroundPoint never re-registers it (only doors are updated on move),
// so a building piece that was spawned and then positioned keeps the cut it had where it spawned, which
// for Wasteland Forts is the preview hovering in front of the player. Calling
// NavMeshObstacleManager::AddObstacle (0x6C0C30) on a reference that is already registered makes the
// manager undo its old cuts and rebuild them from the current 3D (0x6C45E0 -> 0x6C1920 -> 0x6C3520).
//
// What this plugin does: every few frames it walks the loaded cells around the player and, for each
// enabled reference whose base form has the Obstacle flag, remembers its position/rotation/scale. When
// one changes and then holds still for a moment, it asks the manager to rebuild that reference's cut.
// No hooks, no patches: it only calls the engine's own registration function.
//
// Addresses verified against FalloutNV.exe 1.4.0.525 (Steam), disassembled after Steamless:
//   0x6C0720  NavMeshObstacleManager *GetSingleton()           cdecl, no args, returns 0x11D71E0
//   0x6C0C30  void NavMeshObstacleManager::AddObstacle(REFR*)  thiscall, ret 4, gated by
//             bUseObstacleAvoidance:Pathfinding (default 1); queues the ref, processed next manager update
//   TESObjectREFR vtable +0x15C  bool IsObstacle()  -> base form has the 0x02000000 Obstacle flag
//   TESObjectREFR vtable +0x1D0  NiNode *GetNiNode() (what the manager itself uses before processing)
//   Collision layers that produce a cut (collector 0x6C2210): ANIMSTATIC, CLUTTER, PROPS, DEBRIS_LARGE,
//   TRANSPARENT_SMALL_ANIM. STATIC does not.
//
// Many buildable pieces use vanilla meshes whose collision is on the STATIC layer, so flagging them is not
// enough. For player-placed pieces the plugin switches those bodies to ANIMSTATIC on the live object just
// before asking for the cut. Mesh files are not touched. This is the same operation as JIP LN NVSE's
// SetCollisionObjLayerType, and the offsets below are the ones JIP uses for 1.4.0.525. The engine clones the
// mesh again whenever an object's 3D reloads, which puts STATIC back, so a changed root node also counts as
// a change that needs a rebuild.

#include "nvse/PluginAPI.h"
#include "nvse/GameAPI.h"
#include "nvse/GameForms.h"
#include "nvse/GameObjects.h"
#include "nvse/Utilities.h"
#include "nvse/GameData.h"
#include "nvse/GameExtraData.h"
#include "nvse/GameTiles.h"
#include "nvse/GameUI.h"
#include <unordered_map>
#include <vector>
#include <cmath>
#include <algorithm>

IDebugLog gLog("NavCutRefresh.log");

namespace
{
	constexpr UInt32 kAddr_ObstacleManager_GetSingleton = 0x6C0720;
	constexpr UInt32 kAddr_ObstacleManager_AddObstacle = 0x6C0C30;
	constexpr UInt32 kVtbl_IsObstacle = 0x15C;
	constexpr UInt32 kVtbl_GetNiNode = 0x1D0;

	// NiAVObject / Havok layout (JIP LN NVSE internal/netimmerse.h, internal/havok.h)
	constexpr UInt32 kVtbl_NiObject_GetAsNiNode = 0x0C;
	constexpr UInt32 kNiAVObject_CollisionObject = 0x1C;
	constexpr UInt32 kNiNode_ChildData = 0xA0;
	constexpr UInt32 kNiNode_ChildEnd = 0xA6;            // UInt16, first unused slot
	constexpr UInt32 kCollisionObject_WorldObj = 0x10;   // bhkWorldObject*
	constexpr UInt32 kBhkRefObject_HkObject = 0x08;      // hkpWorldObject*
	constexpr UInt32 kHkpWorldObject_World = 0x08;
	constexpr UInt32 kHkpWorldObject_Type = 0x28;        // 1 = hkpRigidBody
	constexpr UInt32 kHkpWorldObject_Layer = 0x2C;       // UInt8
	constexpr UInt32 kVtbl_bhkWorldObject_UpdateCollisionFilter = 0xC4;
	constexpr UInt8 kLayer_Static = 1;
	constexpr UInt8 kLayer_AnimStatic = 2;

	constexpr UInt32 kRefFlag_Disabled = 0x00000800;
	constexpr UInt32 kRefFlag_Deleted = 0x00000020;

	struct Config
	{
		bool enabled = true;
		int scanEveryFrames = 10;          // how often loaded cells are scanned
		int settleMs = 400;                // a moved object must hold still this long before its cut is rebuilt
		int maxRefreshPerScan = 24;        // spreads work out when many objects settle at once
		bool refreshCreatedOnSight = true; // rebuild cuts of player-placed (0xFF) objects once when first seen
		bool fixStaticLayer = true;        // let player-placed pieces with STATIC collision cut navmesh
		int cellRadius = 2;                // exterior cells around the player (2 = the default 5x5 grid)
		bool verbose = false;
		// Wasteland Forts bug fixes
		int shellFXSeconds = 20;           // leftover howitzer shell effects are removed after this long (0 = off)
		bool cleanBlueprints = true;
		bool tankPlan = true;
		bool tankCopiesRemovable = true;
		bool buildAlerts = true;
		bool moveMessages = true;
	} g_cfg;

	struct Tracked
	{
		float pos[3];
		float rot[3];
		float scale;
		void *root;                        // 3D root the last cut was built from
		DWORD changedAt;
		UInt32 lastSeenScan;
		bool pending;
	};

	std::unordered_map<UInt32, Tracked> g_tracked;
	UInt32 g_frame = 0;
	UInt32 g_scan = 0;
	UInt32 g_totalRefreshed = 0;
	UInt32 g_totalLayerFixed = 0;
	bool g_inGame = false;

	template <typename T>
	T VCall(const void *obj, UInt32 offset)
	{
		const UInt32 fn = (*reinterpret_cast<UInt32 *const *>(obj))[offset / 4];
		return ThisStdCall<T>(fn, obj);
	}

	template <typename T>
	T &Field(void *obj, UInt32 offset) { return *reinterpret_cast<T *>(static_cast<UInt8 *>(obj) + offset); }

	bool IsPlayerPlaced(const TESObjectREFR *ref) { return (ref->refID >> 24) == 0xFF; }

	void *RootNode(TESObjectREFR *ref) { return VCall<void *>(ref, kVtbl_GetNiNode); }

	// Moves every STATIC rigid body under obj to ANIMSTATIC. Returns how many were changed.
	int FixStaticLayer(void *obj, int depth = 0)
	{
		if (!obj || depth > 32)
			return 0;
		int changed = 0;
		if (void *col = Field<void *>(obj, kNiAVObject_CollisionObject))
			if (void *worldObj = Field<void *>(col, kCollisionObject_WorldObj))
				if (void *body = Field<void *>(worldObj, kBhkRefObject_HkObject))
					if (Field<UInt8>(body, kHkpWorldObject_Type) == 1 && Field<UInt8>(body, kHkpWorldObject_Layer) == kLayer_Static)
					{
						Field<UInt8>(body, kHkpWorldObject_Layer) = kLayer_AnimStatic;
						if (Field<void *>(body, kHkpWorldObject_World))
							VCall<void>(worldObj, kVtbl_bhkWorldObject_UpdateCollisionFilter);
						++changed;
					}
		if (void *node = VCall<void *>(obj, kVtbl_NiObject_GetAsNiNode))
		{
			void **children = Field<void **>(node, kNiNode_ChildData);
			const UInt16 count = Field<UInt16>(node, kNiNode_ChildEnd);
			for (UInt16 i = 0; children && i < count; ++i)
				changed += FixStaticLayer(children[i], depth + 1);
		}
		return changed;
	}

	void *ObstacleManager() { return CdeclCall<void *>(kAddr_ObstacleManager_GetSingleton); }

	void RefreshObstacle(TESObjectREFR *ref)
	{
		ThisStdCall<void>(kAddr_ObstacleManager_AddObstacle, ObstacleManager(), ref);
	}

	bool Moved(const Tracked &t, const TESObjectREFR *r)
	{
		constexpr float kPos = 0.5f, kRot = 0.002f, kScale = 0.001f;
		return std::fabs(t.pos[0] - r->posX) > kPos || std::fabs(t.pos[1] - r->posY) > kPos ||
			   std::fabs(t.pos[2] - r->posZ) > kPos || std::fabs(t.rot[0] - r->rotX) > kRot ||
			   std::fabs(t.rot[1] - r->rotY) > kRot || std::fabs(t.rot[2] - r->rotZ) > kRot ||
			   std::fabs(t.scale - r->scale) > kScale;
	}

	void Snapshot(Tracked &t, const TESObjectREFR *r)
	{
		t.pos[0] = r->posX; t.pos[1] = r->posY; t.pos[2] = r->posZ;
		t.rot[0] = r->rotX; t.rot[1] = r->rotY; t.rot[2] = r->rotZ;
		t.scale = r->scale;
	}

	bool Candidate(TESObjectREFR *ref)
	{
		if (!ref || ref->typeID != kFormType_TESObjectREFR || !ref->baseForm)
			return false;
		if (ref->flags & (kRefFlag_Disabled | kRefFlag_Deleted))
			return false;
		if (!VCall<bool>(ref, kVtbl_IsObstacle))
			return false;
		return RootNode(ref) != nullptr;
	}

	void CollectCells(std::vector<TESObjectCELL *> &out)
	{
		PlayerCharacter *pc = *g_thePlayer;
		if (!pc || !pc->parentCell)
			return;
		TESObjectCELL *cell = pc->parentCell;
		TESWorldSpace *world = cell->worldSpace;
		if (!world || !cell->cellData || !world->cellMap)
		{
			out.push_back(cell);
			return;
		}
		const SInt32 cx = static_cast<SInt32>(cell->cellData->x);
		const SInt32 cy = static_cast<SInt32>(cell->cellData->y);
		for (SInt32 dx = -g_cfg.cellRadius; dx <= g_cfg.cellRadius; ++dx)
			for (SInt32 dy = -g_cfg.cellRadius; dy <= g_cfg.cellRadius; ++dy)
			{
				const SInt32 x = cx + dx, y = cy + dy;
				const UInt32 key = (static_cast<UInt32>(x) << 16) | (static_cast<UInt32>(y) & 0xFFFF);
				if (TESObjectCELL *c = world->cellMap->Lookup(key))
					out.push_back(c);
			}
	}

	// ---- Wasteland Forts bug fixes ------------------------------------------------------------------------------
	// Form IDs and script variable numbers below are from Wasteland Forts.esm v16.
	constexpr char kModName[] = "Wasteland Forts.esm";
	constexpr UInt32 kForm_ShellFX = 0x0016657C;          // FalloutNV.esm FXNellisArtilleryStrike01
	constexpr UInt32 kID_PlacingQuest = 0x0010B0;         // aaaObjectPlaceingQuest
	constexpr UInt32 kID_MainQuest = 0x001C57;            // aaaSettlementMainQuest
	constexpr UInt32 kID_MainLogic = 0x020001;            // aaaSettlementMainLogic
	constexpr UInt32 kID_Bridge = 0x020085;               // aaaWFFortBridge
	constexpr UInt32 kID_Blueprints = 0x002DF5;           // aaaBlueprintsForm
	constexpr UInt32 kID_IdleListB = 0x0036B0;            // aaaIdleMarkersFormB
	constexpr UInt32 kID_TankBase = 0x0054EC;             // aaaSettlementWaterWell
	constexpr UInt32 kID_TankRef = 0x0054ED;              // WaterWellRef
	constexpr UInt32 kID_TankPlan = 0x000B65;             // aaaSettlementWaterWellING
	constexpr UInt32 kVar_Placing_ActiveMarker = 38, kVar_Placing_Stage = 49;
	constexpr UInt32 kVar_Logic_Stage = 14, kVar_Logic_Started = 33;
	constexpr UInt32 kVar_Bridge_Step = 7, kVar_Bridge_Limit = 19, kVar_Bridge_Min = 20, kVar_Bridge_Hint = 35;
	constexpr UInt32 kAddr_HUDMainMenu = 0x11D96C0;       // HUDMainMenu*

	NVSEConsoleInterface *g_console = nullptr;
	std::unordered_map<UInt32, DWORD> g_shellFX;          // refID -> first seen
	std::vector<UInt32> g_shellFXDone;
	DWORD g_nextSlowFix = 0;
	DWORD g_nextFastFix = 0;
	int g_injectTries = 0;
	bool g_tankPlanTold = false;
	bool g_messagesMoved = false;
	float g_messagesX = 0, g_messagesY = 0;

	template <typename T>
	T *ModForm(UInt32 localID, UInt8 type)
	{
		const UInt8 idx = DataHandler::Get()->GetModIndex(kModName);
		if (idx == 0xFF)
			return nullptr;
		TESForm *form = LookupFormByID((static_cast<UInt32>(idx) << 24) | localID);
		return form && form->typeID == type ? static_cast<T *>(form) : nullptr;
	}

	ScriptLocal *QuestVar(UInt32 questID, UInt32 varID)
	{
		TESQuest *quest = ModForm<TESQuest>(questID, kFormType_TESQuest);
		return quest && quest->scriptEventList ? quest->scriptEventList->GetVariable(varID) : nullptr;
	}

	// def is returned when the quest or variable isn't there, so callers can choose what "unknown" means
	double QuestNum(UInt32 questID, UInt32 varID, double def)
	{
		const ScriptLocal *var = QuestVar(questID, varID);
		return var ? var->data : def;
	}

	const char *NameOf(TESForm *form)
	{
		const char *name = form ? GetFullName(form) : nullptr;
		return name && *name ? name : "<no name>";
	}

	// The howitzer drops one of these per shell and never removes it, so it plays again whenever the area loads.
	void NoteShellFX(TESObjectREFR *ref, DWORD now)
	{
		if (g_cfg.shellFXSeconds <= 0 || !ref || !ref->baseForm || ref->baseForm->refID != kForm_ShellFX)
			return;
		if (!IsPlayerPlaced(ref) || (ref->flags & kRefFlag_Deleted))
			return;
		const auto it = g_shellFX.emplace(ref->refID, now).first;
		if (now - it->second >= static_cast<DWORD>(g_cfg.shellFXSeconds) * 1000)
			g_shellFXDone.push_back(ref->refID);
	}

	// Called after the cell walk, so no object list is changed while it is being read.
	void RemoveOldShellFX()
	{
		for (const UInt32 id : g_shellFXDone)
		{
			TESForm *form = LookupFormByID(id);
			if (form && form->typeID == kFormType_TESObjectREFR && g_console)
			{
				auto *ref = static_cast<TESObjectREFR *>(form);
				g_console->RunScriptLine2("Disable", ref, true);
				g_console->RunScriptLine2("MarkForDelete", ref, true);
				_MESSAGE("removed leftover howitzer shell effect %08X", id);
			}
			g_shellFX.erase(id);
		}
		g_shellFXDone.clear();
	}

	bool SafeBlueprintType(UInt8 type)
	{
		switch (type)
		{
		case kFormType_TESObjectACTI:
		case kFormType_BGSTerminal:
		case kFormType_TESObjectBOOK:
		case kFormType_TESObjectCONT:
		case kFormType_TESObjectDOOR:
		case kFormType_TESObjectLIGH:
		case kFormType_TESObjectMISC:
		case kFormType_TESObjectSTAT:
		case kFormType_BGSStaticCollection:
		case kFormType_BGSMovableStatic:
		case kFormType_TESObjectTREE:
		case kFormType_TESFlora:
		case kFormType_TESFurniture:
		case kFormType_TESKey:
		case kFormType_AlchemyItem:
		case kFormType_BGSNote:
		case kFormType_TESObjectIMOD:
			return true;
		default:
			return false;
		}
	}

	// Scrolling the Blueprints tab spawns each entry. Entries that can't be spawned safely are taken out of the list.
	void CleanBlueprints()
	{
		auto *list = ModForm<BGSListForm>(kID_Blueprints, kFormType_BGSListForm);
		if (!list)
			return;
		int removed = 0;
		for (SInt32 i = static_cast<SInt32>(list->Count()) - 1; i >= 0; --i)
		{
			TESForm *form = list->GetNthForm(i);
			const char *why = nullptr;
			if (!form)
				why = "missing (its mod is gone)";
			else if ((form->refID >> 24) == 0xFF)
				why = "made during play, not from a plugin";
			else if (!SafeBlueprintType(form->typeID))
				why = "a type that can't be built";
			else if (form == ModForm<TESForm>(kID_TankBase, kFormType_TESObjectACTI))
				why = "the fort has one Water Tank; copies don't work";
			if (!why)
				continue;
			_MESSAGE("blueprint %d removed: %08X type %02X \"%s\" - %s", i + 1, form ? form->refID : 0,
					 form ? form->typeID : 0, NameOf(form), why);
			list->RemoveNthForm(i);
			++removed;
		}
		if (removed)
		{
			char msg[128];
			sprintf_s(msg, "Wasteland Forts: %d unsafe blueprint%s removed.", removed, removed == 1 ? "" : "s");
			QueueUIMessage(msg, 0, nullptr, nullptr, 4.0f, false);
		}
	}

	// Scrap mode takes player-placed objects whose base is in one of the builder's lists. The Water Tank is in none,
	// so extra tanks could never be removed. The real one isn't player-placed and stays protected. This list is the
	// safest place: the menu only counts its partner list, so an extra entry at the end is never shown.
	void MakeTankCopiesRemovable()
	{
		auto *list = ModForm<BGSListForm>(kID_IdleListB, kFormType_BGSListForm);
		auto *tank = ModForm<TESForm>(kID_TankBase, kFormType_TESObjectACTI);
		if (list && tank && list->GetIndexOf(tank) < 0)
			list->AddAt(tank, eListEnd);
	}

	SInt32 PlayerItemCount(TESForm *item)
	{
		auto *xChanges = static_cast<ExtraContainerChanges *>((*g_thePlayer)->extraDataList.GetByType(kExtraData_ContainerChanges));
		if (!xChanges || !xChanges->data || !xChanges->data->objList)
			return 0;
		const auto *entry = xChanges->data->objList->FindForItem(item);
		return entry ? entry->countDelta : 0;
	}

	// The mod can already move the tank ("build it again"), but placing the tank uses up the plan and, unlike other
	// buildings, it can't be broken down to get it back. Not before stage 20: the tutorial waits for the plan to go.
	void KeepTankPlan()
	{
		const auto *quest = ModForm<TESQuest>(kID_MainQuest, kFormType_TESQuest);
		auto *plan = ModForm<TESForm>(kID_TankPlan, kFormType_TESObjectMISC);
		if (!quest || !plan || !g_console || quest->currentStage < 20)
			return;
		if (QuestNum(kID_MainLogic, kVar_Logic_Started, 0) != 1 || QuestNum(kID_MainLogic, kVar_Logic_Stage, 1) != 0 ||
			QuestNum(kID_Bridge, kVar_Bridge_Step, 1) != 0 || PlayerItemCount(plan) > 0)
			return;
		char line[64];
		sprintf_s(line, "AddItem %08X 1 1", plan->refID);
		g_console->RunScriptLine2(line, *g_thePlayer, true);
		if (!g_tankPlanTold)
		{
			g_tankPlanTold = true;
			_MESSAGE("Water Tank plan given back");
			QueueUIMessage("Water Tank plan added. Build it again to move your fort's tank.", 0, nullptr, nullptr, 5.0f, false);
		}
	}

	Tile *HUDTile()
	{
		Menu *hud = *reinterpret_cast<Menu **>(kAddr_HUDMainMenu);
		return hud ? reinterpret_cast<Tile *>(hud->tile) : nullptr;
	}

	float TileNum(Tile *tile, const char *trait)
	{
		const Tile::Value *val = tile ? tile->GetValueName(trait) : nullptr;
		return val ? val->num : 0.0f;
	}

	void SetTileNum(Tile *tile, const char *trait, float num)
	{
		Tile::Value *val = tile ? tile->GetValueName(trait) : nullptr;
		if (val && val->num != num)
			CALL_MEMBER_FN(tile, SetFloatValue)(val->id, num, true);
	}

	void SetTileStr(Tile *tile, const char *trait, const char *str)
	{
		Tile::Value *val = tile ? tile->GetValueName(trait) : nullptr;
		if (val && (!val->str || strcmp(val->str, str) != 0))
			CALL_MEMBER_FN(tile, SetStringValue)(val->id, str, true);
	}

	// Text for the banner, or false when the piece can go where it is. The mod works out the hint itself.
	bool RangeWarning(char (&out)[160])
	{
		const int hint = static_cast<int>(QuestNum(kID_Bridge, kVar_Bridge_Hint, 0));
		if ((hint != 2 && hint != 3) || QuestNum(kID_PlacingQuest, kVar_Placing_Stage, 0) != 2)
			return false;
		const ScriptLocal *marker = QuestVar(kID_PlacingQuest, kVar_Placing_ActiveMarker);
		TESForm *form = marker && marker->formId ? LookupFormByID(marker->formId) : nullptr;
		const auto *tank = ModForm<TESObjectREFR>(kID_TankRef, kFormType_TESObjectREFR);
		if (!form || form->typeID != kFormType_TESObjectREFR || !tank)
			return false;
		const auto *ref = static_cast<TESObjectREFR *>(form);
		const float dx = ref->posX - tank->posX, dy = ref->posY - tank->posY, dz = ref->posZ - tank->posZ;
		const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
		const double limit = QuestNum(kID_Bridge, kVar_Bridge_Limit, 0), least = QuestNum(kID_Bridge, kVar_Bridge_Min, 0);
		if (hint == 3)
			sprintf_s(out, "OUTSIDE THE FORT - move %.0f units closer to the Water Tank", (std::max)(1.0, dist - limit));
		else
			sprintf_s(out, "TOO CLOSE - move %.0f units away from the Water Tank", (std::max)(1.0, least - dist));
		return true;
	}

	void UpdateBuildHUD()
	{
		Tile *hud = HUDTile();
		Tile *build = hud ? hud->GetChild("WFBuild") : nullptr;
		if (!build)
			return;
		const bool open = TileNum(build, "_on") != 0;
		const float left = TileNum(build, "x"), width = TileNum(build, "_w");

		if (g_cfg.buildAlerts)
		{
			Tile *alert = hud->GetChild("WFAlert");
			if (!alert && g_console && g_injectTries < 4)
			{
				// same two spellings of the path Wasteland Forts tries
				g_console->RunScriptLine2(g_injectTries++ % 2 == 0
					? "InjectUIXML \"HUDMainMenu\" \"Data\\menus\\prefabs\\WFFixes\\alert.xml\""
					: "InjectUIXML \"HUDMainMenu\" \"menus\\prefabs\\WFFixes\\alert.xml\"", nullptr, true);
				alert = hud->GetChild("WFAlert");
				if (alert || g_injectTries == 4)
					_MESSAGE(alert ? "alert banner loaded" : "alert banner did NOT load (is menus\\prefabs\\WFFixes\\alert.xml installed?)");
			}
			if (alert)
			{
				char msg[160];
				const bool warn = open && RangeWarning(msg);
				if (warn)
				{
					SetTileNum(alert, "_cx", left + width / 2);
					SetTileStr(alert, "_msg", msg);
				}
				SetTileNum(alert, "_on", warn ? 1.0f : 0.0f);
			}
		}

		// The item list sits on top of the game's corner messages: shift them clear of it while the menu is open.
		if (Tile *messages = hud->GetChild("Messages"))
		{
			if (open && g_cfg.moveMessages)
			{
				if (!g_messagesMoved)
				{
					g_messagesX = TileNum(messages, "x");
					g_messagesY = TileNum(messages, "y");
					g_messagesMoved = true;
				}
				SetTileNum(messages, "x", left + 395);
				SetTileNum(messages, "y", 160);
			}
			else if (g_messagesMoved)
			{
				SetTileNum(messages, "x", g_messagesX);
				SetTileNum(messages, "y", g_messagesY);
				g_messagesMoved = false;
			}
		}
	}

	void RunFixes()
	{
		const DWORD now = GetTickCount();
		if (static_cast<SInt32>(now - g_nextFastFix) >= 0)
		{
			g_nextFastFix = now + 100;
			UpdateBuildHUD();
		}
		if (static_cast<SInt32>(now - g_nextSlowFix) < 0)
			return;
		g_nextSlowFix = now + 1000;
		if (g_cfg.tankCopiesRemovable)
			MakeTankCopiesRemovable();
		if (QuestNum(kID_PlacingQuest, kVar_Placing_Stage, 1) != 0) // only touch lists while nothing is being built
			return;
		if (g_cfg.cleanBlueprints)
			CleanBlueprints();
		if (g_cfg.tankPlan)
			KeepTankPlan();
	}

	void ResetFixes()
	{
		g_shellFX.clear();
		g_shellFXDone.clear();
		g_injectTries = 0;
		g_tankPlanTold = false;
		g_nextFastFix = g_nextSlowFix = GetTickCount() + 2000; // let the save's scripts start first
	}

	void Scan()
	{
		++g_scan;
		const DWORD now = GetTickCount();
		int budget = g_cfg.maxRefreshPerScan;
		std::vector<TESObjectCELL *> cells;
		CollectCells(cells);

		for (TESObjectCELL *cell : cells)
		{
			for (auto *node = cell->objectList.Head(); node; node = node->next)
			{
				TESObjectREFR *ref = node->data;
				NoteShellFX(ref, now);
				if (!Candidate(ref))
					continue;
				void *root = RootNode(ref);
				auto it = g_tracked.find(ref->refID);
				if (it == g_tracked.end())
				{
					Tracked t{};
					Snapshot(t, ref);
					t.root = root;
					t.changedAt = now;
					t.lastSeenScan = g_scan;
					t.pending = g_cfg.refreshCreatedOnSight && IsPlayerPlaced(ref);
					g_tracked.emplace(ref->refID, t);
					continue;
				}
				Tracked &t = it->second;
				t.lastSeenScan = g_scan;
				const bool reloaded = t.root != root && g_cfg.fixStaticLayer && IsPlayerPlaced(ref);
				if (Moved(t, ref) || reloaded)
				{
					Snapshot(t, ref);
					t.root = root;
					t.changedAt = now;
					t.pending = true;
				}
				else if (t.pending && budget > 0 && now - t.changedAt >= static_cast<DWORD>(g_cfg.settleMs))
				{
					const int fixed = g_cfg.fixStaticLayer && IsPlayerPlaced(ref) ? FixStaticLayer(root) : 0;
					g_totalLayerFixed += fixed;
					RefreshObstacle(ref);
					t.pending = false;
					--budget;
					++g_totalRefreshed;
					if (g_cfg.verbose)
						_MESSAGE("refreshed %08X (base %08X) at %.0f %.0f %.0f, STATIC bodies fixed: %d", ref->refID, ref->baseForm->refID,
								 ref->posX, ref->posY, ref->posZ, fixed);
				}
			}
		}

		RemoveOldShellFX();

		if ((g_scan & 63) == 0) // forget refs that have been out of range for a while
		{
			for (auto it = g_tracked.begin(); it != g_tracked.end();)
				it = (g_scan - it->second.lastSeenScan > 64) ? g_tracked.erase(it) : std::next(it);
		}
	}

	void ReadConfig()
	{
		char path[MAX_PATH];
		GetModuleFileNameA(nullptr, path, MAX_PATH);
		char *slash = strrchr(path, '\\');
		if (slash)
			*(slash + 1) = 0;
		strcat_s(path, "Data\\NVSE\\Plugins\\NavCutRefresh.ini");
		auto get = [&](const char *key, int def) { return static_cast<int>(GetPrivateProfileIntA("Main", key, def, path)); };
		g_cfg.enabled = get("bEnabled", 1) != 0;
		g_cfg.scanEveryFrames = (std::max)(1, get("iScanEveryFrames", g_cfg.scanEveryFrames));
		g_cfg.settleMs = (std::max)(0, get("iSettleMs", g_cfg.settleMs));
		g_cfg.maxRefreshPerScan = (std::max)(1, get("iMaxRefreshPerScan", g_cfg.maxRefreshPerScan));
		g_cfg.refreshCreatedOnSight = get("bRefreshPlayerPlacedOnLoad", 1) != 0;
		g_cfg.fixStaticLayer = get("bFixStaticLayer", 1) != 0;
		g_cfg.cellRadius = (std::clamp)(get("iCellRadius", g_cfg.cellRadius), 0, 5);
		g_cfg.verbose = get("bVerboseLog", 0) != 0;
		auto fix = [&](const char *key, int def) { return static_cast<int>(GetPrivateProfileIntA("Fixes", key, def, path)); };
		g_cfg.shellFXSeconds = fix("iRemoveShellEffectsAfter", g_cfg.shellFXSeconds);
		g_cfg.cleanBlueprints = fix("bRemoveUnsafeBlueprints", 1) != 0;
		g_cfg.tankPlan = fix("bKeepWaterTankPlan", 1) != 0;
		g_cfg.tankCopiesRemovable = fix("bExtraTanksCanBeScrapped", 1) != 0;
		g_cfg.buildAlerts = fix("bBuildMenuAlerts", 1) != 0;
		g_cfg.moveMessages = fix("bMoveMessagesInBuildMenu", 1) != 0;
		_MESSAGE("fixes: shellFX=%ds blueprints=%d tankPlan=%d tankCopies=%d alerts=%d messages=%d", g_cfg.shellFXSeconds,
				 g_cfg.cleanBlueprints, g_cfg.tankPlan, g_cfg.tankCopiesRemovable, g_cfg.buildAlerts, g_cfg.moveMessages);
		_MESSAGE("config: enabled=%d scanEvery=%d settleMs=%d maxPerScan=%d refreshOnLoad=%d fixStatic=%d radius=%d verbose=%d",
				 g_cfg.enabled, g_cfg.scanEveryFrames, g_cfg.settleMs, g_cfg.maxRefreshPerScan,
				 g_cfg.refreshCreatedOnSight, g_cfg.fixStaticLayer, g_cfg.cellRadius, g_cfg.verbose);
	}

	void MessageHandler(NVSEMessagingInterface::Message *msg)
	{
		switch (msg->type)
		{
		case NVSEMessagingInterface::kMessage_PostLoadGame:
		case NVSEMessagingInterface::kMessage_NewGame:
			g_tracked.clear();
			ResetFixes();
			g_inGame = true;
			break;
		case NVSEMessagingInterface::kMessage_ExitToMainMenu:
		case NVSEMessagingInterface::kMessage_PreLoadGame:
			g_tracked.clear();
			g_inGame = false;
			if (g_cfg.verbose)
				_MESSAGE("session total refreshed: %u, STATIC bodies fixed: %u", g_totalRefreshed, g_totalLayerFixed);
			break;
		case NVSEMessagingInterface::kMessage_MainGameLoop:
			if (!g_cfg.enabled || !g_inGame)
				break;
			if (++g_frame % g_cfg.scanEveryFrames == 0)
				Scan();
			RunFixes();
			break;
		default:
			break;
		}
	}
}

// Exported through exports.def, same as xNVSE's nvse_plugin_example.
bool NVSEPlugin_Query(const NVSEInterface *nvse, PluginInfo *info)
{
	info->infoVersion = PluginInfo::kInfoVersion;
	info->name = "NavCutRefresh";
	info->version = 3;
	if (nvse->isEditor)
		return false;
	if (nvse->runtimeVersion != RUNTIME_VERSION_1_4_0_525)
	{
		_ERROR("unsupported runtime %08X (addresses are for 1.4.0.525 only)", nvse->runtimeVersion);
		return false;
	}
	return true;
}

bool NVSEPlugin_Load(NVSEInterface *nvse)
{
	ReadConfig();
	g_console = static_cast<NVSEConsoleInterface *>(nvse->QueryInterface(kInterface_Console));
	auto *messaging = static_cast<NVSEMessagingInterface *>(nvse->QueryInterface(kInterface_Messaging));
	messaging->RegisterListener(nvse->GetPluginHandle(), "NVSE", MessageHandler);
	_MESSAGE("NavCutRefresh loaded");
	return true;
}
