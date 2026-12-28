;; ============================================================================
;; analog_lay_lib.il — PDK-Agnostic Cadence Virtuoso SKILL Engine (PCell + Routing)
;; ============================================================================
;; Part of analog-layout-skills (GPL-3.0).
;; Zero proprietary PDK rules are hardcoded in this file!
;; Supports both native Foundry PCell instantiation (dbCreateParamInstByMasterName)
;; and deterministic interconnect/guard-ring/via/pin generation.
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

procedure(als_pcell_inst(cv instName pdkLib pdkCell x y @optional (orient "R0") (paramList nil))
  let((inst)
    unless(ddGetObj(pdkLib pdkCell "layout")
      error("[ALS] Native PDK PCell master %s/%s/layout not found! Check cds.lib and your local PDK profile." pdkLib pdkCell)
    )
    inst = dbCreateParamInstByMasterName(
      cv
      pdkLib
      pdkCell
      "layout"
      instName
      list(x y)
      orient
      1
      paramList
    )
    unless(inst
      error("[ALS] Failed to instantiate native PCell %s (%s/%s)." instName pdkLib pdkCell)
    )
    inst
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
      printf("[ALS][WARN] ViaDef '%s' not found in techfile; verify your local PDK profile.\n" viaDefName)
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

procedure(als_inst_term_bbox(inst termName)
  ;; Read back the live evaluated terminal bounding box of a native Foundry PCell in parent coordinates.
  let((mcv term figs x0 y0 x1 y1 bb)
    mcv = inst~>master
    when(mcv
      term = dbFindTermByName(mcv termName)
      when(term
        foreach(pin term~>pins
          foreach(fig pin~>figs
            bb = dbTransformBBox(fig~>bBox inst~>transform)
            if(x0 == nil then
              x0 = caar(bb) y0 = cadar(bb) x1 = caadr(bb) y1 = cadadr(bb)
            else
              x0 = min(x0 caar(bb)) y0 = min(y0 cadar(bb))
              x1 = max(x1 caadr(bb)) y1 = max(y1 cadadr(bb))
            )
          )
        )
      )
    )
    if(x0 != nil then list(list(x0 y0) list(x1 y1)) else nil)
  )
)

printf("[ALS] Loaded analog_lay_lib.il (native PCell + routing engine) successfully.\n")
