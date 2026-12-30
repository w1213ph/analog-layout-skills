;; ============================================================================
;; analog_lay_lib.il — PDK-Agnostic Cadence Virtuoso SKILL Engine (PCell + Routing)
;; ============================================================================
;; Part of analog-layout-skills (GPL-3.0).
;; Zero proprietary PDK rules are hardcoded in this file!
;; Supports both native Foundry PCell instantiation (dbCreateParamInstByMasterName)
;; and deterministic interconnect/guard-ring/via/pin generation.
;; ============================================================================

defvar(ALS_LAYER_TBL   makeTable("alsLayerTbl" nil))
defvar(ALS_VIA_TBL     makeTable("alsViaTbl" nil))
defvar(ALS_PIN_TXT_TBL makeTable("alsPinTxtTbl" nil))

procedure(als_reset_pdk()
  ALS_LAYER_TBL   = makeTable("alsLayerTbl" nil)
  ALS_VIA_TBL     = makeTable("alsViaTbl" nil)
  ALS_PIN_TXT_TBL = makeTable("alsPinTxtTbl" nil)
  t
)

procedure(als_reg_layer(logicalName virtuosoLayer @optional (purpose "drawing"))
  ALS_LAYER_TBL[logicalName] = list(virtuosoLayer purpose)
  t
)

procedure(als_reg_pin_text_layer(logicalLayer textLayer @optional (purpose "drawing"))
  ALS_PIN_TXT_TBL[logicalLayer] = list(textLayer purpose)
  t
)

procedure(als_snap(v @optional (grid 0.005))
  if(and(numberp(grid) grid > 0.0) then
    round(v / grid) * grid
  else
    v
  )
)

procedure(als_reg_via(logicalVia viaDefName cutSize cutSpacing)
  ALS_VIA_TBL[logicalVia] = list(viaDefName cutSize cutSpacing)
  t
)

procedure(als_open_cell(libName cellName @optional (viewName "layout_ai_v001") (allowOverwriteExisting nil))
  let((cv)
    unless(ddGetObj(libName)
      error("[ALS] Target Virtuoso library '%s' does not exist. Create or attach techfile first." libName)
    )
    ;; Non-destructive guard: NEVER overwrite ANY existing view (official 'layout' OR prior candidate views) unless explicitly authorized!
    when(and(ddGetObj(libName cellName viewName) not(allowOverwriteExisting))
      error("[ALS][PROTECTED] Refusing to overwrite existing view %s/%s/%s! Use als_open_candidate_cell() or pass allowOverwriteExisting=t." libName cellName viewName)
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

procedure(als_pcell_inst_aligned(cv instName pdkLib pdkCell x0 y0 x1 y1 @optional (orient "R0") (paramList nil) (alignMode "center") (grid 0.005))
  ;; Instantiate a native PDK PCell and snap-align its live evaluated OA bbox to target IR region [x0,y0,x1,y1].
  ;; Supports alignMode: "center" (invariant to symmetric NW/implant halos), "bbox_ll" (lower-left), or "origin".
  let((inst bb dx dy)
    inst = als_pcell_inst(cv instName pdkLib pdkCell x0 y0 orient paramList)
    bb = inst~>bBox
    when(and(bb alignMode != "origin")
      if(alignMode == "bbox_ll" then
        dx = als_snap(x0 - caar(bb) grid)
        dy = als_snap(y0 - cadar(bb) grid)
      else
        dx = als_snap(0.5 * (x0 + x1) - 0.5 * (caar(bb) + caadr(bb)) grid)
        dy = als_snap(0.5 * (y0 + y1) - 0.5 * (cadar(bb) + cadadr(bb)) grid)
      )
      when(or(abs(dx) > 1e-6 abs(dy) > 1e-6)
        dbMoveFig(inst cv list(list(dx dy) "R0"))
      )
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
  let((lpp vlayer pinLpp txtLpp rect drect net term dirMap cx cy)
    lpp = ALS_LAYER_TBL[logicalLayer]
    unless(lpp
      error("[ALS] Unregistered pin layer: %s" logicalLayer)
    )
    vlayer = car(lpp)
    pinLpp = list(vlayer "pin")
    txtLpp = ALS_PIN_TXT_TBL[logicalLayer]
    cx = 0.5 * (x0 + x1)
    cy = 0.5 * (y0 + y1)
    dirMap = case(direction
      ("input"  "input")
      ("output" "output")
      (t        "inputOutput")
    )
    drect = dbCreateRect(cv lpp list(list(x0 y0) list(x1 y1)))
    rect  = dbCreateRect(cv pinLpp list(list(x0 y0) list(x1 y1)))
    net   = dbMakeNet(cv pinName)
    dbAddFigToNet(drect net)
    term = dbCreateTerm(net pinName dirMap)
    dbCreatePin(net rect pinName term)
    dbCreateLabel(cv pinLpp list(cx cy) pinName "centerCenter" "R0" "roman" 0.25)
    when(txtLpp
      dbCreateLabel(cv txtLpp list(cx cy) pinName "centerCenter" "R0" "roman" 0.25)
    )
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

procedure(als_verify_pcell_readback(inst expectedName @optional (expectedW 0.0) (expectedH 0.0) (expectedTerms nil) (absTol 0.25) (relTol 0.10) (strict t) (expectedLib "") (expectedCell "") (expectedParams nil))
  ;; Deep live OA readback: verifies exact PDK lib/cell/superMaster identity, effective CDF params,
  ;; tight hybrid bbox envelope max(absTol, relTol*dim), and transformed pin shapes for EVERY expected terminal!
  let((mcv bb bw bh wTol hTol tcnt missingTerms emptyTerms actualLib actualCell pname pval prop actualVal paramErrs)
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
    actualLib = inst~>libName
    actualCell = inst~>cellName
    when(and(stringp(expectedLib) strlen(expectedLib) > 0 actualLib != expectedLib)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' library mismatch: actual='%s' != expected='%s'!" expectedName actualLib expectedLib)
      else
        printf("[ALS][WARN] Native PCell '%s' lib mismatch: %s != %s.\n" expectedName actualLib expectedLib)
      )
    )
    when(and(stringp(expectedCell) strlen(expectedCell) > 0 actualCell != expectedCell)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' master cell mismatch: actual='%s' != expected='%s'!" expectedName actualCell expectedCell)
      else
        printf("[ALS][WARN] Native PCell '%s' cell mismatch: %s != %s.\n" expectedName actualCell expectedCell)
      )
    )
    paramErrs = nil
    foreach(pspec expectedParams
      pname = car(pspec)
      pval = caddr(pspec)
      prop = dbFindProp(inst pname)
      when(and(null(prop) mcv~>parameters)
        if(listp(mcv~>parameters) then
          prop = car(setof(p mcv~>parameters p~>name == pname))
        else
          prop = dbFindProp(mcv~>parameters pname)
          when(and(null(prop) listp(mcv~>parameters~>value))
            prop = car(setof(p mcv~>parameters~>value p~>name == pname))
          )
        )
      )
      when(and(null(prop) mcv~>superMaster mcv~>superMaster~>parameters)
        if(listp(mcv~>superMaster~>parameters) then
          prop = car(setof(p mcv~>superMaster~>parameters p~>name == pname))
        else
          prop = dbFindProp(mcv~>superMaster~>parameters pname)
        )
      )
      if(null(prop) then
        let((icdf cp)
          icdf = errset(cdfGetInstCDF(inst) nil)
          when(and(icdf car(icdf))
            cp = cdfFindParamByName(car(icdf) pname)
          )
          if(cp then
            actualVal = cp~>value
          else
            paramErrs = cons(sprintf(nil "%s=MISSING" pname) paramErrs)
            actualVal = nil
          )
        )
      else
        actualVal = prop~>value
      )
      when(or(prop actualVal != nil)
        when(and(numberp(pval) numberp(actualVal) abs(actualVal - pval) > max(1e-9 0.02 * abs(pval)))
          paramErrs = cons(sprintf(nil "%s=%g!=%g" pname actualVal pval) paramErrs)
        )
        when(and(stringp(pval) stringp(actualVal) actualVal != pval)
          paramErrs = cons(sprintf(nil "%s=%s!=%s" pname actualVal pval) paramErrs)
        )
        when(cadr(pspec) == "boolean"
          let((expB actB)
            expB = if(pval t nil)
            actB = if(or(null(actualVal) actualVal == "FALSE" actualVal == "false" actualVal == "nil" actualVal == 0) nil t)
            when(expB != actB
              paramErrs = cons(sprintf(nil "%s=%L!=%L" pname actualVal pval) paramErrs)
            )
          )
        )
      )
    )
    when(paramErrs
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' effective parameter mismatch: %L!" expectedName reverse(paramErrs))
      else
        printf("[ALS][WARN] Native PCell '%s' effective parameter mismatch: %L.\n" expectedName reverse(paramErrs))
      )
    )
    bw = caadr(bb) - caar(bb)
    bh = cadadr(bb) - cadar(bb)
    wTol = max(absTol relTol * expectedW)
    hTol = max(absTol relTol * expectedH)
    when(and(expectedW > 0.0 abs(bw - expectedW) > wTol)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' live width %.3f differs from IR expected %.3f (> hybrid tol %.3f)!" expectedName bw expectedW wTol)
      else
        printf("[ALS][WARN] Native PCell '%s' live width %.3f != %.3f.\n" expectedName bw expectedW)
      )
    )
    when(and(expectedH > 0.0 abs(bh - expectedH) > hTol)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' live height %.3f differs from IR expected %.3f (> hybrid tol %.3f)!" expectedName bh expectedH hTol)
      else
        printf("[ALS][WARN] Native PCell '%s' live height %.3f != %.3f.\n" expectedName bh expectedH)
      )
    )
    missingTerms = nil
    emptyTerms = nil
    foreach(tname expectedTerms
      if(null(dbFindTermByName(mcv tname)) then
        missingTerms = cons(tname missingTerms)
      else
        when(null(als_inst_term_shapes(inst tname))
          emptyTerms = cons(tname emptyTerms)
        )
      )
    )
    when(or(missingTerms emptyTerms)
      if(strict then
        error("[ALS][FATAL] Native PCell '%s' terminal readback failed (missing=%L emptyShapes=%L)!" expectedName missingTerms emptyTerms)
      else
        printf("[ALS][WARN] Native PCell '%s' terminal readback issues (missing=%L empty=%L).\n" expectedName missingTerms emptyTerms)
      )
    )
    t
  )
)

procedure(als_verify_terminal_landing(cv inst instName termName expectedLogicalLayer expectedNet @optional (tol 0.02) (strict t))
  ;; Verify that actual parent interconnect (metal shape OR via on expectedLayer belonging to expectedNet)
  ;; physically intersects at least one transformed pin shape of native PCell inst/termName!
  let((lpp vlayer tshapes matched sh sbb sl lyrHit fig fbb fnet vbb vhdr l1 l2)
    lpp = ALS_LAYER_TBL[expectedLogicalLayer]
    vlayer = if(lpp then car(lpp) else expectedLogicalLayer)
    tshapes = als_inst_term_shapes(inst termName)
    matched = nil
    when(tshapes
      foreach(fig cv~>shapes
        when(and(not(matched) fig~>layerName == vlayer)
          fnet = if(fig~>net then fig~>net~>name else "")
          when(or(expectedNet == "" fnet == expectedNet)
            fbb = fig~>bBox
            foreach(sh tshapes
              sbb = cadr(sh)
              sl = caar(sh)
              lyrHit = or(sl == vlayer sl == expectedLogicalLayer)
              when(and(lyrHit
                       caar(fbb) <= caadr(sbb) + tol caar(sbb) <= caadr(fbb) + tol
                       cadar(fbb) <= cadadr(sbb) + tol cadar(sbb) <= cadadr(fbb) + tol)
                matched = t
              )
            )
          )
        )
      )
      unless(matched
        foreach(v cv~>vias
          unless(matched
            fnet = if(v~>net then v~>net~>name else "")
            vhdr = v~>viaHeader~>viaDef
            l1 = if(vhdr then vhdr~>layer1~>name else "")
            l2 = if(vhdr then vhdr~>layer2~>name else "")
            when(and(or(expectedNet == "" fnet == expectedNet) or(l1 == vlayer l2 == vlayer))
              vbb = v~>bBox
              foreach(sh tshapes
                sbb = cadr(sh)
                when(and(caar(vbb) <= caadr(sbb) + tol caar(sbb) <= caadr(vbb) + tol
                         cadar(vbb) <= cadadr(sbb) + tol cadar(sbb) <= cadadr(vbb) + tol)
                  matched = t
                )
              )
            )
          )
        )
      )
    )
    unless(matched
      if(strict then
        error("[ALS][FATAL] TERMINAL_LANDING_MISMATCH: %s.%s expected net '%s' on layer '%s' does NOT land on any transformed PCell pin shape!" instName termName expectedNet vlayer)
      else
        printf("[ALS][WARN] TERMINAL_LANDING_MISMATCH: %s.%s net '%s' layer '%s'.\n" instName termName expectedNet vlayer)
      )
    )
    matched
  )
)

procedure(als_export_pcell_readback_json(cv outPath)
  ;; Stage-1 -> Stage-2 calibration export: dumps live evaluated PCell lib/cell/orient/bboxes/props and transformed terminal shapes to JSON!
  let((fp first inst bb firstT tsh firstS sbb firstP prop)
    fp = outfile(outPath "w")
    unless(fp error("[ALS] Cannot open readback file %s" outPath))
    fprintf(fp "{\n  \"cell\": \"%s\",\n  \"view\": \"%s\",\n  \"instances\": [\n" cv~>cellName cv~>viewName)
    first = t
    foreach(inst cv~>instances
      when(inst~>master
        unless(first fprintf(fp ",\n"))
        first = nil
        bb = inst~>bBox
        fprintf(fp "    {\"name\": \"%s\", \"lib\": \"%s\", \"cell\": \"%s\", \"orient\": \"%s\", \"bbox\": [%.4f, %.4f, %.4f, %.4f], \"params\": {"
          inst~>name inst~>libName inst~>cellName inst~>orient caar(bb) cadar(bb) caadr(bb) cadadr(bb))
        firstP = t
        foreach(prop inst~>prop
          when(or(numberp(prop~>value) stringp(prop~>value))
            unless(firstP fprintf(fp ", "))
            firstP = nil
            if(numberp(prop~>value) then
              fprintf(fp "\"%s\": %g" prop~>name float(prop~>value))
            else
              fprintf(fp "\"%s\": \"%s\"" prop~>name prop~>value)
            )
          )
        )
        fprintf(fp "}, \"terminals\": {")
        firstT = t
        foreach(term inst~>master~>terminals
          unless(firstT fprintf(fp ", "))
          firstT = nil
          fprintf(fp "\"%s\": [" term~>name)
          firstS = t
          foreach(sh als_inst_term_shapes(inst term~>name)
            unless(firstS fprintf(fp ", "))
            firstS = nil
            sbb = cadr(sh)
            fprintf(fp "{\"layer\": \"%s\", \"bbox\": [%.4f, %.4f, %.4f, %.4f]}"
              caar(sh) caar(sbb) cadar(sbb) caadr(sbb) cadadr(sbb))
          )
          fprintf(fp "]")
        )
        fprintf(fp "}}")
      )
    )
    fprintf(fp "\n  ]\n}\n")
    close(fp)
    t
  )
)

printf("[ALS] Loaded analog_lay_lib.il (native PCell + strict ViaDef + non-destructive candidate view engine) successfully.\n")
