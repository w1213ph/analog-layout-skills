;; ============================================================================
;; analog_lay_lib.il — PDK-Agnostic Cadence Virtuoso SKILL Helper Engine
;; ============================================================================
;; Part of analog-layout-skills (GPL-3.0).
;; Zero proprietary PDK rules are hardcoded in this file!
;; All layer names and via definitions are injected at runtime from your local
;; PDK profile JSON via als_reg_layer() and als_reg_via().
;; ============================================================================

defvar(ALS_LAYER_TBL makeTable("alsLayerTbl" nil))
defvar(ALS_VIA_TBL   makeTable("alsViaTbl" nil))

procedure(als_reset_pdk()
  ALS_LAYER_TBL = makeTable("alsLayerTbl" nil)
  ALS_VIA_TBL   = makeTable("alsViaTbl" nil)
  t
)

procedure(als_reg_layer(logicalName virtuosoLayer @optional (purpose "drawing"))
  ALS_LAYER_TBL[logicalName] = list(virtuosoLayer purpose)
  t
)

procedure(als_reg_via(logicalVia viaDefName cutSize cutSpacing)
  ALS_VIA_TBL[logicalVia] = list(viaDefName cutSize cutSpacing)
  t
)

procedure(als_open_cell(libName cellName @optional (viewName "layout"))
  let((cv)
    unless(ddGetObj(libName)
      error("[ALS] Target Virtuoso library '%s' does not exist. Create or attach techfile first." libName)
    )
    cv = dbOpenCellViewByType(libName cellName viewName "maskLayout" "w")
    unless(cv
      error("[ALS] Failed to open %s/%s/%s for write." libName cellName viewName)
    )
    cv
  )
)

procedure(als_rect(cv logicalLayer x0 y0 x1 y1 @optional (netName ""))
  let((lpp fig net)
    lpp = ALS_LAYER_TBL[logicalLayer]
    unless(lpp
      error("[ALS] Unregistered logical layer: %s" logicalLayer)
    )
    fig = dbCreateRect(cv lpp list(list(x0 y0) list(x1 y1)))
    when(and(stringp(netName) strlen(netName) > 0)
      net = dbMakeNet(cv netName)
      dbAddFigToNet(fig net)
    )
    fig
  )
)

procedure(als_pr_boundary(cv x0 y0 x1 y1)
  dbCreatePRBoundary(cv list(list(x0 y0) list(x1 y0) list(x1 y1) list(x0 y1)))
)

procedure(als_via_array(cv logicalVia cx cy rows cols @optional (netName ""))
  let((vinfo viaDefName tech tfViaDef via net)
    vinfo = ALS_VIA_TBL[logicalVia]
    unless(vinfo
      error("[ALS] Unregistered logical via: %s" logicalVia)
    )
    viaDefName = car(vinfo)
    tech = techGetTechFile(cv)
    tfViaDef = techFindViaDefByName(tech viaDefName)
    if(tfViaDef then
      via = dbCreateVia(
        cv
        tfViaDef
        list(cx cy)
        "R0"
        list(list("cutRows" rows) list("cutColumns" cols))
      )
      when(and(via stringp(netName) strlen(netName) > 0)
        net = dbMakeNet(cv netName)
        dbAddFigToNet(via net)
      )
      via
    else
      printf("[ALS][WARN] ViaDef '%s' not found in techfile; check your local PDK profile.\n" viaDefName)
      nil
    )
  )
)

procedure(als_pin(cv logicalLayer pinName x0 y0 x1 y1 @optional (direction "inputOutput"))
  let((lpp vlayer pinLpp rect net term dirMap)
    lpp = ALS_LAYER_TBL[logicalLayer]
    unless(lpp
      error("[ALS] Unregistered pin layer: %s" logicalLayer)
    )
    vlayer = car(lpp)
    pinLpp = list(vlayer "pin")
    dirMap = case(direction
      ("input"  "input")
      ("output" "output")
      (t        "inputOutput")
    )
    rect = dbCreateRect(cv pinLpp list(list(x0 y0) list(x1 y1)))
    net  = dbMakeNet(cv pinName)
    term = dbCreateTerm(net pinName dirMap)
    dbCreatePin(net rect pinName term)
    dbCreateLabel(cv pinLpp list(0.5*(x0+x1) 0.5*(y0+y1)) pinName "centerCenter" "R0" "roman" 0.25)
    rect
  )
)

printf("[ALS] Loaded analog_lay_lib.il successfully.\n")
