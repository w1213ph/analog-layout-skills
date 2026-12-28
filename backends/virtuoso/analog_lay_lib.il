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

procedure(als_open_cell(libName cellName @optional (viewName "layout_ai_v001") (allowOverwriteBaseline nil))
  let((cv)
    unless(ddGetObj(libName)
      error("[ALS] Target Virtuoso library '%s' does not exist. Create or attach techfile first." libName)
    )
    ;; Non-destructive baseline guard: NEVER overwrite an existing official 'layout' view unless explicitly authorized!
    when(and(viewName == "layout" ddGetObj(libName cellName "layout") not(allowOverwriteBaseline))
      error("[ALS][PROTECTED] Refusing to overwrite existing baseline %s/%s/layout! Use als_open_candidate_cell() or pass allowOverwriteBaseline=t." libName cellName)
    )
    cv = dbOpenCellViewByType(libName cellName viewName "maskLayout" "w")
    unless(cv
      error("[ALS] Failed to open %s/%s/%s for write." libName cellName viewName)
    )
    cv
  )
)

procedure(als_open_candidate_cell(libName cellName @optional (prefix "layout_ai_v"))
  ;; Allocate the next non-destructive candidate view (e.g. layout_ai_v001, layout_ai_v002, ...)
  let((idx vname)
    unless(ddGetObj(libName)
      error("[ALS] Target Virtuoso library '%s' does not exist." libName)
    )
    idx = 1
    vname = sprintf(nil "%s%03d" prefix idx)
    while(ddGetObj(libName cellName vname)
      idx = idx + 1
      vname = sprintf(nil "%s%03d" prefix idx)
    )
    printf("[ALS] Opening non-destructive candidate view %s/%s/%s (baseline protected).\n" libName cellName vname)
    dbOpenCellViewByType(libName cellName vname "maskLayout" "w")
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

procedure(als_via_array(cv logicalVia cx cy rows cols @optional (netName "") (strict t))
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
      unless(via
        if(strict then
          error("[ALS][FATAL] dbCreateVia failed for ViaDef '%s' at (%.4f %.4f) on net '%s'; aborting save!" viaDefName cx cy netName)
        else
          printf("[ALS][WARN] dbCreateVia returned nil for '%s' at (%.4f %.4f).\n" viaDefName cx cy)
        )
      )
      when(and(via stringp(netName) strlen(netName) > 0)
        net = dbMakeNet(cv netName)
        dbAddFigToNet(via net)
      )
      via
    else
      if(strict then
        error("[ALS][FATAL] ViaDef '%s' not found in techfile; aborting candidate cell save (prevents open-circuit OA)!" viaDefName)
      else
        printf("[ALS][WARN] ViaDef '%s' not found in techfile; verify your local PDK profile.\n" viaDefName)
        nil
      )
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

procedure(als_inst_term_shapes(inst termName)
  ;; Read back EVERY individual physical metal pin shape (list of (lpp bbox)) of a native PCell terminal
  ;; in parent coordinates (avoids treating hollow gaps between disconnected multi-finger stripes as legal landing!).
  let((mcv term out bb)
    out = nil
    mcv = inst~>master
    when(mcv
      term = dbFindTermByName(mcv termName)
      when(term
        foreach(pin term~>pins
          foreach(fig pin~>figs
            bb = dbTransformBBox(fig~>bBox inst~>transform)
            out = cons(list(fig~>lpp bb) out)
          )
        )
      )
    )
    reverse(out)
  )
)

procedure(als_verify_inst_term_landing(inst termName x y @optional (tol 0.02))
  ;; Verify that coordinate (x y) physically lands on an actual metal pin shape of native PCell inst/termName.
  let((shapes hit bb)
    shapes = als_inst_term_shapes(inst termName)
    hit = nil
    foreach(sh shapes
      bb = cadr(sh)
      when(and(x >= caar(bb) - tol x <= caadr(bb) + tol y >= cadar(bb) - tol y <= cadadr(bb) + tol)
        hit = t
      )
    )
    hit
  )
)

procedure(als_verify_pcell_readback(inst expectedName @optional (strict t))
  ;; Read back live evaluated native PCell bbox & terminal shapes before saving candidate OA.
  let((mcv bb tcnt)
    mcv = inst~>master
    bb = inst~>bBox
    tcnt = if(mcv then length(mcv~>terminals) else 0)
    when(or(null(mcv) null(bb) tcnt == 0)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' failed live OA readback (master/bbox/terminals empty)!" expectedName)
      else
        printf("[ALS][WARN] Native PCell '%s' readback empty.\n" expectedName)
      )
    )
    t
  )
)

printf("[ALS] Loaded analog_lay_lib.il (native PCell + strict ViaDef + non-destructive candidate view engine) successfully.\n")
