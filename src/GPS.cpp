#include "GPS.h"

void GPS::Run()
{
	logger = util::Logger(cfg.LOGFILE_ENABLED);

	plugin::Events::gameProcessEvent += [this]() { this->GameEventHandle(); };

	plugin::Events::drawRadarOverlayEvent += [this]() { this->DrawRadarOverlayHandle(); };

	plugin::Events::drawRadarEvent += [this]() { this->DrawHudEventHandle(); };
}

void GPS::calculatePath(const CVector &destPosn, short &nodesCount, CNodeAddress *resultNodes, float &gpsDistance)
{
	if (!pPaths || !player)
		return;

	bool respectTraffic = false;
	bool waterNav = false;

	if (player->m_pVehicle)
	{
		respectTraffic = (player->m_pVehicle->m_nVehicleSubClass != VEHICLE_BOAT &&
						  player->m_pVehicle->m_nVehicleSubClass != VEHICLE_BMX &&
						  cfg.RESPECT_LANE_DIRECTION);
		waterNav = (player->m_pVehicle->m_nVehicleSubClass == VEHICLE_BOAT && cfg.ENABLE_WATER_GPS);
	}

	pPaths->DoPathSearch(
		0, player->GetPosition(), CNodeAddress(), destPosn, resultNodes, &nodesCount, MAX_NODE_POINTS, &gpsDistance,
		999999.0f, NULL, 999999.0f, respectTraffic, CNodeAddress(), false, waterNav);
}

void GPS::requestTargetPath(CVector destPosn)
{
	if (targetFuture.valid() && targetFuture.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
		return;

	// [FIX 3] Снимок данных в главном потоке — async не должен читать player/pPaths/cfg.
	CPathFind *paths = pPaths;
	CPed *pl = player;
	if (!paths || !pl)
		return;

	const CVector startPos = pl->GetPosition();

	bool respectTraffic = false;
	bool waterNav = false;
	if (pl->m_pVehicle)
	{
		respectTraffic = (pl->m_pVehicle->m_nVehicleSubClass != VEHICLE_BOAT &&
						  pl->m_pVehicle->m_nVehicleSubClass != VEHICLE_BMX &&
						  cfg.RESPECT_LANE_DIRECTION);
		waterNav = (pl->m_pVehicle->m_nVehicleSubClass == VEHICLE_BOAT && cfg.ENABLE_WATER_GPS);
	}

	try
	{
		// [FIX 9] try/catch вокруг std::async (иначе std::system_error -> terminate)
		targetFuture = std::async(std::launch::async, [this, paths, startPos, destPosn, respectTraffic, waterNav]() {
			try
			{
				short nodesCountTemp = 0;
				float distanceTemp = 0.0f;
				std::array<CNodeAddress, MAX_NODE_POINTS> nodesTemp{};

				paths->DoPathSearch(0, startPos, CNodeAddress(), destPosn, nodesTemp.data(), &nodesCountTemp,
									MAX_NODE_POINTS, &distanceTemp, 999999.0f, NULL, 999999.0f, respectTraffic,
									CNodeAddress(), false, waterNav);

				std::lock_guard<std::mutex> lock(pathMutex);
				targetNodesCount = nodesCountTemp;
				targetDistance = distanceTemp;
				std::copy(nodesTemp.begin(), nodesTemp.end(), t_ResultNodes.begin());
			}
			catch (const std::exception &e)
			{
				logger.Log(e.what());
			}
		});
	}
	catch (const std::exception &e)
	{
		logger.Log(e.what());
	}
}

void GPS::requestMissionPath(CVector destPosn)
{
	if (missionFuture.valid() && missionFuture.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
		return;

	// [FIX 3] Снимок данных в главном потоке.
	CPathFind *paths = pPaths;
	CPed *pl = player;
	if (!paths || !pl)
		return;

	const CVector startPos = pl->GetPosition();

	bool respectTraffic = false;
	bool waterNav = false;
	if (pl->m_pVehicle)
	{
		respectTraffic = (pl->m_pVehicle->m_nVehicleSubClass != VEHICLE_BOAT &&
						  pl->m_pVehicle->m_nVehicleSubClass != VEHICLE_BMX &&
						  cfg.RESPECT_LANE_DIRECTION);
		waterNav = (pl->m_pVehicle->m_nVehicleSubClass == VEHICLE_BOAT && cfg.ENABLE_WATER_GPS);
	}

	try
	{
		missionFuture = std::async(std::launch::async, [this, paths, startPos, destPosn, respectTraffic, waterNav]() {
			try
			{
				short nodesCountTemp = 0;
				float distanceTemp = 0.0f;
				std::array<CNodeAddress, MAX_NODE_POINTS> nodesTemp{};

				paths->DoPathSearch(0, startPos, CNodeAddress(), destPosn, nodesTemp.data(), &nodesCountTemp,
									MAX_NODE_POINTS, &distanceTemp, 999999.0f, NULL, 999999.0f, respectTraffic,
									CNodeAddress(), false, waterNav);

				std::lock_guard<std::mutex> lock(pathMutex);
				missionNodesCount = nodesCountTemp;
				missionDistance = distanceTemp;
				std::copy(nodesTemp.begin(), nodesTemp.end(), m_ResultNodes.begin());
			}
			catch (const std::exception &e)
			{
				logger.Log(e.what());
			}
		});
	}
	catch (const std::exception &e)
	{
		logger.Log(e.what());
	}
}

// Events

void GPS::DrawRadarOverlayHandle()
{
	if (!pPaths || !util::NavEnabled(this->cfg, player))
		return;

	if (renderTargetRoute)
	{
		std::lock_guard<std::mutex> lock(pathMutex);
		this->renderPath(targetTracePos, -1, false, targetNodesCount, t_ResultNodes.data(), targetDistance,
						 t_LineVerts.data());
	}

	// [FIX 5] mTrace может быть висячим — проверяем m_nBlipDisplay и m_nCounter через ms_RadarTrace.
	if (renderMissionRoute && mTrace && mTrace->m_nBlipDisplay >= 2)
	{
		try
		{
			this->renderMissionTrace(mTrace);
		}
		catch (const std::exception &e)
		{
			logger.Log(e.what());
			renderMissionRoute = false;
		}
	}
}

void GPS::GameEventHandle()
{
	if (!pPaths)
	{
		pPaths = reinterpret_cast<CPathFind *>(plugin::patch::GetPointer(0x44D0F5));
		if (!pPaths)
			pPaths = &ThePaths;
	}

	player = FindPlayerPed(0);
	if (!player)
		return;

	renderTargetRoute = FrontEndMenuManager.m_nTargetBlipIndex == 0 ? false : true;

	if (!mTrace)
		renderMissionRoute = false;
	else
	{
		// [FIX 5] Проверяем, что mTrace всё ещё указывает на живой блип того же типа.
		renderMissionRoute = mTrace->m_bInUse;
		if (mTrace->m_nBlipDisplay < 2 ||
			DistanceBetweenPoints(player->GetPosition(), mTrace->m_vecPos) <= cfg.DISABLE_PROXIMITY)
		{
			renderMissionRoute = false;
		}

		if (!renderMissionRoute)
			mTrace = nullptr;
	}

	if (!util::NavEnabled(this->cfg, player))
	{
		renderMissionRoute = false;
		return;
	}

	if (FrontEndMenuManager.m_nTargetBlipIndex &&
		CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_nCounter ==
			HIWORD(FrontEndMenuManager.m_nTargetBlipIndex) &&
		CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_nBlipDisplay &&
		DistanceBetweenPoints(player->GetPosition(),
							  CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_vecPos) <=
			cfg.DISABLE_PROXIMITY)
	{
		CRadar::ClearBlip(FrontEndMenuManager.m_nTargetBlipIndex);
		FrontEndMenuManager.m_nTargetBlipIndex = 0;
		renderTargetRoute = false;
	}

	if (FrontEndMenuManager.m_nTargetBlipIndex &&
		CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_nCounter ==
			HIWORD(FrontEndMenuManager.m_nTargetBlipIndex) &&
		CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_nBlipDisplay)
	{
		targetTracePos = CRadar::ms_RadarTrace[LOWORD(FrontEndMenuManager.m_nTargetBlipIndex)].m_vecPos;
		this->requestTargetPath(targetTracePos);
		renderTargetRoute = true;
	}

	try
	{
		if (CTheScripts::IsPlayerOnAMission())
		{
			float bestDist = std::numeric_limits<float>::infinity();
			tRadarTrace *bestTrace = nullptr;

			for (int i = 0; i < 375; ++i)
			{
				tRadarTrace *trace = &CRadar::ms_RadarTrace[i];
				if (trace && trace->m_nRadarSprite == 0 && trace->m_nBlipDisplay > 1)
				{
					float d = DistanceBetweenPoints(player->GetPosition(), trace->m_vecPos);
					if (d < bestDist)
					{
						bestDist = d;
						bestTrace = trace;
					}
				}
			}

			mTrace = bestTrace;
			renderMissionRoute = bestTrace != nullptr;
		}
		else
		{
			renderMissionRoute = false;
		}
	}
	catch (const std::exception &e)
	{
		logger.Log(e.what());
		renderMissionRoute = false;
	}
}

void GPS::DrawHudEventHandle()
{
	if (!cfg.ENABLE_DISTANCE_TEXT)
		return;

	if (!util::NavEnabled(this->cfg, player) || !player)
		return;

	// [FIX 5] Проверяем mTrace перед разыменованием.
	if (renderMissionRoute && this->mTrace && this->mTrace->m_nBlipDisplay >= 2)
	{
		CFont::SetOrientation(ALIGN_CENTER);
		CFont::SetColor(SetupColor(this->mTrace->m_nColour, this->mTrace->m_bFriendly, cfg));
		CFont::SetBackground(false, false);
		CFont::SetWrapx(500.0f);
		CFont::SetScale(0.3f * static_cast<float>(RsGlobal.maximumWidth) / 640.0f,
						0.6f * static_cast<float>(RsGlobal.maximumHeight) / 448.0f);
		CFont::SetFontStyle(FONT_SUBTITLES);
		CFont::SetProportional(true);
		CFont::SetDropShadowPosition(1);
		CFont::SetDropColor(CRGBA(0, 0, 0, 180));

		CVector2D point;
		CRadar::TransformRadarPointToScreenSpace(point, CVector2D(0.0f, -1.0f));
		CFont::PrintString(
			point.x, point.y + 8.0f * static_cast<float>(RsGlobal.maximumHeight) / 448.0f,
			(char *)util::makeDist(DistanceBetweenPoints(FindPlayerCoors(0), destVec), cfg.DISTANCE_UNITS).c_str());
	}

	// [FIX 7] Проверка индекса/счётчика/валидности перед доступом к ms_RadarTrace.
	if (renderTargetRoute && FrontEndMenuManager.m_nTargetBlipIndex)
	{
		const unsigned int idx = LOWORD(FrontEndMenuManager.m_nTargetBlipIndex);
		if (idx < 375 &&
			CRadar::ms_RadarTrace[idx].m_nCounter == HIWORD(FrontEndMenuManager.m_nTargetBlipIndex) &&
			CRadar::ms_RadarTrace[idx].m_nBlipDisplay)
		{
			CFont::SetOrientation(ALIGN_CENTER);
			CFont::SetColor(cfg.GPS_LINE_CLR);

			CFont::SetBackground(false, false);
			CFont::SetWrapx(500.0f);
			CFont::SetScale(0.3f * static_cast<float>(RsGlobal.maximumWidth) / 640.0f,
							0.6f * static_cast<float>(RsGlobal.maximumHeight) / 448.0f);
			CFont::SetFontStyle(FONT_SUBTITLES);
			CFont::SetProportional(true);
			CFont::SetDropShadowPosition(1);
			CFont::SetDropColor(CRGBA(0, 0, 0, 180));

			CVector2D point;
			CRadar::TransformRadarPointToScreenSpace(point, CVector2D(0.0f, 1.0f));
			CFont::PrintString(
				point.x, point.y - 20.0f * static_cast<float>(RsGlobal.maximumHeight) / 448.0f,
				(char *)util::makeDist(
					DistanceBetweenPoints(CVector(player->GetPosition()), CVector(CRadar::ms_RadarTrace[idx].m_vecPos)),
					cfg.DISTANCE_UNITS)
					.c_str());
		}
	}
}

// Rendering

void GPS::renderPath(CVector tracePos, short color, bool friendly, short &nodesCount, CNodeAddress *resultNodes,
					 float &gpsDistance, RwIm2DVertex *lineVerts)
{
	if (!pPaths || nodesCount <= 0 || !resultNodes || !lineVerts || !player)
	{
		return;
	}

	// [FIX 1] Клампим nodesCount, чтобы не выйти за границы tmpNodePoints/resultNodes/lineVerts.
	if (nodesCount > MAX_NODE_POINTS)
		nodesCount = MAX_NODE_POINTS;

	// [FIX 1] Максимум вершин (4 на сегмент).
	const unsigned int maxVerts = static_cast<unsigned int>(MAX_NODE_POINTS) * 4u;

	for (int i = 0; i < nodesCount; i++)
	{
		currentNode = pPaths->GetPathNode(resultNodes[i]);
		if (!currentNode)
		{
			// [FIX 12] Не рисуем мусор — точка совпадает с предыдущей.
			if (i > 0)
				tmpNodePoints[i] = tmpNodePoints[i - 1];
			continue;
		}

		nodePosn = currentNode->GetNodeCoors();

		CRadar::TransformRealWorldPointToRadarSpace(tmpPoint, CVector2D(nodePosn.x, nodePosn.y));
		if (!FrontEndMenuManager.m_bDrawRadarOrMap)
		{
			CRadar::TransformRadarPointToScreenSpace(tmpNodePoints[i], tmpPoint);
		}
		else
		{
			CRadar::LimitRadarPoint(tmpPoint);
			CRadar::TransformRadarPointToScreenSpace(tmpNodePoints[i], tmpPoint);
			tmpNodePoints[i].x *= static_cast<float>(RsGlobal.maximumWidth) / 640.0f;
			tmpNodePoints[i].y *= static_cast<float>(RsGlobal.maximumHeight) / 448.0f;
			CRadar::LimitToMap(&tmpNodePoints[i].x, &tmpNodePoints[i].y);
		}
	}

	CRect scissorRect(0, 0, 0, 0);
	bool scissorEnabled = false;
	if (!FrontEndMenuManager.m_bDrawRadarOrMap &&
		reinterpret_cast<D3DCAPS9 const *>(RwD3D9GetCaps())->RasterCaps & D3DPRASTERCAPS_SCISSORTEST)
	{
		RECT rect;
		CVector2D posn;
		CRadar::TransformRadarPointToScreenSpace(posn, CVector2D(-1.0f, -1.0f));
		rect.left = static_cast<LONG>(posn.x + 2.0f);
		rect.bottom = static_cast<LONG>(posn.y - 2.0f);
		CRadar::TransformRadarPointToScreenSpace(posn, CVector2D(1.0f, 1.0f));
		rect.right = static_cast<LONG>(posn.x - 2.0f);
		rect.top = static_cast<LONG>(posn.y + 2.0f);
		reinterpret_cast<IDirect3DDevice9 *>(GetD3DDevice())->SetRenderState(D3DRS_SCISSORTESTENABLE, TRUE);
		reinterpret_cast<IDirect3DDevice9 *>(GetD3DDevice())->SetScissorRect(&rect);
		scissorEnabled = true;

		scissorRect.Grow(rect.left, rect.right, rect.top, rect.bottom);
	}

	RwRenderStateSet(rwRENDERSTATETEXTURERASTER, NULL);

	CRGBA vColor = SetupColor(color, friendly, cfg);

	vertIndex = 0;
	for (int i = 0; i + 1 < nodesCount; i++)
	{
		// [FIX 1] Не пишем за границы lineVerts.
		if (static_cast<unsigned int>(vertIndex) + 4u > maxVerts)
			break;

		vColor = SetupColor(color, friendly, cfg);

		dir = tmpNodePoints[i + 1] - tmpNodePoints[i];
		angle = atan2(dir.y, dir.x);

		if (!FrontEndMenuManager.m_bDrawRadarOrMap)
		{
			shift[0].x = cosf(angle - M_PI_2) * cfg.GPS_LINE_WIDTH;
			shift[0].y = sinf(angle - M_PI_2) * cfg.GPS_LINE_WIDTH;
			shift[1].x = cosf(angle + M_PI_2) * cfg.GPS_LINE_WIDTH;
			shift[1].y = sinf(angle + M_PI_2) * cfg.GPS_LINE_WIDTH;
		}
		else
		{
			float mp = FrontEndMenuManager.m_fMapZoom - 140.0f;
			if (mp < 140.0f)
				mp = 140.0f;
			else if (mp > 960.0f)
				mp = 960.0f;
			mp = mp / 960.0f + 0.4f;
			shift[0].x = cosf(angle - M_PI_2) * cfg.GPS_LINE_WIDTH * mp;
			shift[0].y = sinf(angle - M_PI_2) * cfg.GPS_LINE_WIDTH * mp;
			shift[1].x = cosf(angle + M_PI_2) * cfg.GPS_LINE_WIDTH * mp;
			shift[1].y = sinf(angle + M_PI_2) * cfg.GPS_LINE_WIDTH * mp;
		}

		if (scissorRect.IsPointInside(tmpNodePoints[i]) ||
			(scissorRect.bottom + scissorRect.top + scissorRect.left + scissorRect.right) == 0)
		{
			util::Setup2dVertex(lineVerts[vertIndex + 0], tmpNodePoints[i].x + shift[0].x,
								tmpNodePoints[i].y + shift[0].y, vColor);
			util::Setup2dVertex(lineVerts[vertIndex + 1], tmpNodePoints[i].x + shift[1].x,
								tmpNodePoints[i].y + shift[1].y, vColor);
			util::Setup2dVertex(lineVerts[vertIndex + 2], tmpNodePoints[i + 1].x + shift[0].x,
								tmpNodePoints[i + 1].y + shift[0].y, vColor);
			util::Setup2dVertex(lineVerts[vertIndex + 3], tmpNodePoints[i + 1].x + shift[1].x,
								tmpNodePoints[i + 1].y + shift[1].y, vColor);
			vertIndex += 4;
		}
	}

	// [FIX 1] Не вызываем primitive с 0 вершин.
	if (vertIndex > 0)
		RwIm2DRenderPrimitive(rwPRIMTYPETRISTRIP, lineVerts, vertIndex);

	if (scissorEnabled)
	{
		reinterpret_cast<IDirect3DDevice9 *>(GetD3DDevice())->SetRenderState(D3DRS_SCISSORTESTENABLE, FALSE);
	}

	// [FIX 2] УБРАНО: gpsDistance += ... (рос каждый кадр, портил targetDistance/missionDistance).
	// Дистанция уже посчитана DoPathSearch в calculatePath.
	(void)gpsDistance;
}

void GPS::renderMissionTrace(tRadarTrace *trace)
{
	if (!trace)
		return;

	if (trace->m_nBlipDisplay < 2)
	{
		renderMissionRoute = false;
		return;
	}

	switch (trace->m_nBlipType)
	{
	case 1:
		if (cfg.ENABLE_MOVING)
		{
			// [FIX 6] Проверка на nullptr — объект мог быть удалён.
			CVehicle *veh = CPools::GetVehicle(trace->m_nEntityHandle);
			if (!veh)
			{
				renderMissionRoute = false;
				return;
			}
			destVec = veh->GetPosition();
		}
		else
		{
			renderMissionRoute = false;
			return;
		}
		break;
	case 2:
		if (cfg.ENABLE_MOVING)
		{
			// [FIX 6]
			CPed *ped = CPools::GetPed(trace->m_nEntityHandle);
			if (!ped)
			{
				renderMissionRoute = false;
				return;
			}
			destVec = ped->GetPosition();
		}
		else
		{
			renderMissionRoute = false;
			return;
		}
		break;
	case 3:
	{
		// [FIX 6]
		CObject *obj = CPools::GetObject(trace->m_nEntityHandle);
		if (!obj)
		{
			renderMissionRoute = false;
			return;
		}
		destVec = obj->GetPosition();
		break;
	}
	case 6:
	case 8:
	case 0:
		return;
	case 7:
		renderMissionRoute = false;
		logger.Log("Pickup detected. Not providing GPS navigation!");
		return;
	default:
		destVec = trace->m_vecPos;
		break;
	}

	if (renderMissionRoute)
	{
		this->requestMissionPath(destVec);
		std::lock_guard<std::mutex> lock(pathMutex);
		this->renderPath(destVec, trace->m_nColour, trace->m_bFriendly, missionNodesCount, m_ResultNodes.data(),
						 missionDistance, m_LineVerts.data());
	}
}
