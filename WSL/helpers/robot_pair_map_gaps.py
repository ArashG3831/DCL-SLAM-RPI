"""Small shared-map receipt-gap calculation for pair viewers."""
GAP_THRESHOLD_S = 7.5

def summarize(handoff_s, receipts_s, now_s, threshold_s=GAP_THRESHOLD_S):
    """Count post-handoff silent intervals over threshold; resumed gaps stop."""
    if handoff_s is None:
        return {"available": True, "started": False, "gap_count": 0,
                "total_gap_s": 0.0, "current_gap_s": 0.0, "received": 0}
    try:
        start=float(handoff_s); now=max(start,float(now_s))
        receipts=sorted(float(x) for x in receipts_s if start <= float(x) <= now)
    except (TypeError,ValueError):
        return {"available": False, "started": True, "gap_count": 0,
                "total_gap_s": 0.0, "current_gap_s": 0.0, "received": 0}
    anchor=start; count=0; total=0.0
    for received in receipts:
        gap=received-anchor
        if gap > threshold_s:
            count += 1; total += gap
        anchor=received
    current=max(0.0,now-anchor)
    if current > threshold_s:
        count += 1; total += current
    return {"available": True, "started": True, "gap_count": count,
            "total_gap_s": total, "current_gap_s": current if current > threshold_s else 0.0,
            "received": len(receipts)}
