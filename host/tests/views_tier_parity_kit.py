"""L's tiers alike across NAT, SIM and the stand-in (test_views_tier)."""


def test_l_tier_parity_across_nat_sim_and_standin(report):
    """Pressing L keeps NAT cobalt HW, SIM yellow SIL, EMU cyan Renode, and STAND-IN grey everywhere."""
    from terminal import menu_diagram, menu_nodes
    from terminal.ui.marquee import HAS_WIDE

    hum_nat_nb = menu_nodes.plan_of('humanoid', 'COM4', board='emulated', free=5, has_renode=True)
    hum_nat_pr = menu_nodes.plan_of('humanoid', 'COM4', board=None, free=5, has_renode=True)
    hum_sim = menu_nodes.plan_of('humanoid', 'native://', board=True, free=5, has_renode=True)
    hum_stand = menu_nodes.plan_of('humanoid', 'native://', simulated=True, board=False, free=5, has_renode=True)
    quad_nat = menu_nodes.plan_of('heliquad', 'COM4', board='emulated', free=5, has_renode=True)
    sess_nb = menu_nodes.plan_of('session', 'COM4', board='emulated', free=5, has_renode=True)

    nat_rows = menu_diagram.diagram_lines(hum_nat_nb, 108, now=0.0, art_h=17, allow_3d=False)
    nat_compact = menu_diagram.diagram_lines(hum_nat_nb, 58, now=0.0, include_header=False, art_h=4, allow_3d=False)
    sim_rows = menu_diagram.diagram_lines(hum_sim, 108, now=0.0, art_h=17, allow_3d=False)
    nat_txt = '\n'.join(r.plain for r in nat_rows)
    sim_txt = '\n'.join(r.plain for r in sim_rows)

    bz_nb = menu_nodes.bezel_title(hum_nat_nb, 108, 'HUMANOID')
    bz_pr = menu_nodes.bezel_title(hum_nat_pr, 108, 'HUMANOID')
    bz_sim = menu_nodes.bezel_title(hum_sim, 108, 'HUMANOID')
    bz_stand = menu_nodes.bezel_title(hum_stand, 108, 'HUMANOID')
    sub_nb = menu_diagram.bezel_subtitle(hum_nat_nb)
    sub_pr = menu_diagram.bezel_subtitle(hum_nat_pr)
    sub_stand = menu_diagram.bezel_subtitle(hum_stand)

    nat_ok = ((hum_nat_nb.nat, hum_nat_nb.sim, quad_nat.nat, sess_nb.nat) == (20, 0, 4, 1)
              and 'USB-RS485' in nat_txt and 'NATIVE SIL' in sim_txt
              and ' SW' not in '\n'.join(r.plain for r in nat_rows[1:18])
              and ' SW' not in '\n'.join(r.plain for r in nat_compact[:4])
              and all(b in nat_txt for b in ('LA', 'LL', 'RL', 'RA', 'AX'))
              and any(s.style == 'node.nat' for r in nat_rows[1:18] for s in r.spans)
              and not any(s.style == 'node.sim' for r in nat_rows[1:18] for s in r.spans)
              and menu_nodes.row_rack(hum_nat_nb).spans[0].style == 'node.nat'
              and menu_nodes.band_rack(sess_nb).spans[1].style == 'node.nat.bar')
    bezel_ok = (all(HAS_WIDE(t.plain) is None for t in (bz_nb, bz_pr, bz_sim, bz_stand, sub_nb, sub_pr, sub_stand))
                and any(s.style == 'chip.nat' for s in bz_nb.spans)
                and not any(s.style == 'chip.sim' for s in bz_nb.spans)
                and 'NO BOARD' in bz_nb.plain and 'NO BOARD' not in bz_pr.plain
                and '20 HW (NO BOARD)' in sub_nb.plain and '20 HW ->' in sub_pr.plain
                and any(s.style == 'chip.sim' for s in bz_sim.spans)
                and any(s.style == 'chip.stand' for s in bz_stand.spans)
                and 'STAND-IN' in sub_stand.plain)
    from terminal import compiling, menu_roster
    compiling.note('board', 'X')
    try:
        comp_rows, _cp, _cn = menu_roster.roster_rows(0, 'emulator://', now=0.0)
    finally:
        compiling.done('board')
    comp_ok = menu_nodes.METER_ONE in comp_rows[1].plain.split('COMPILING')[0]
    report.check('L -> NAT keeps cobalt HW across masthead, rows, bezels, and all nodes',
                 nat_ok and bezel_ok and comp_ok, (nat_ok, bezel_ok, comp_ok))
