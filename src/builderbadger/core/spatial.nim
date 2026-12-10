## Spatial queries and assembly contact reports.
##
## Port of `sculta-core/src/spatial.rs`. Only the contact types are ported so
## far; clearance/section queries land when the corresponding ops are ported.

type
  ContactKind* = enum
    ckIntersecting
    ckFlushContact
    ckNearGap
    ckDisjoint

  PartContact* = object
    a*: string
    b*: string
    kind*: ContactKind
    minDistance*: float

func asStr*(k: ContactKind): string =
  case k
  of ckIntersecting: "INTERSECTING"
  of ckFlushContact: "CONTACT"
  of ckNearGap: "NEAR_GAP"
  of ckDisjoint: "DISJOINT"
