//-----------------------------------------------------------------------------
// Routines to write and read our .slvs file format.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

#define VERSION_STRING "\261\262\263" "SolveSpaceREVa"

static int StrStartsWith(const char *str, const char *start) {
    return memcmp(str, start, strlen(start)) == 0;
}

//-----------------------------------------------------------------------------
// Clear and free all the dynamic memory associated with our currently-loaded
// sketch. This does not leave the program in an acceptable state (with the
// references created, and so on), so anyone calling this must fix that later.
//-----------------------------------------------------------------------------
void SolveSpaceUI::ClearExisting() {
    UndoClearStack(&redo);
    UndoClearStack(&undo);
    UndoClearStack(&redoAside);
    UndoClearStack(&redoRemembered);
    lastRemembered = {};
    undoSteps = 0;

    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        g->Clear();
    }

    SK.constraint.Clear();
    SK.request.Clear();
    SK.group.Clear();
    SK.groupOrder.Clear();
    SK.style.Clear();

    SK.entity.Clear();
    SK.param.Clear();
    images.clear();

    // A freedom being shaken, and the image last fitted, are of the sketch
    // that's gone: let go of, not put back in what's loaded.
    freedomShake.shaking = false;
    freedomShake.freedoms.clear();
    freedomShake.params.clear();
    freedomShake.at.clear();
    freedomShake.shown = -1;
    imageFit = {};
}

hGroup SolveSpaceUI::CreateDefaultDrawingGroup() {
    Group g = {};

    // And an empty group, for the first stuff the user draws.
    g.visible = true;
    g.name = C_("group-name", "sketch-in-plane");
    g.type = Group::Type::DRAWING_WORKPLANE;
    g.subtype = Group::Subtype::WORKPLANE_BY_POINT_ORTHO;
    g.order = 1;
    g.predef.q = Quaternion::From(1, 0, 0, 0);
    hRequest hr = Request::HREQUEST_REFERENCE_XY;
    g.predef.origin = hr.entity(1);
    SK.AddGroupAndAssignId(&g);
    SK.GetGroup(g.h)->activeWorkplane = g.h.entity(0);
    return g.h;
}

void SolveSpaceUI::NewFile() {
    ClearExisting();
    ForgetPoseWalk();

    // Our initial group, that contains the references.
    Group g = {};
    g.visible = true;
    g.name = C_("group-name", "#references");
    g.type = Group::Type::DRAWING_3D;
    g.order = 0;
    g.h = Group::HGROUP_REFERENCES;
    SK.group.Add(&g);

    // Let's create three two-d coordinate systems, for the coordinate
    // planes; these are our references, present in every sketch.
    Request r = {};
    r.type = Request::Type::WORKPLANE;
    r.group = Group::HGROUP_REFERENCES;
    r.workplane = Entity::FREE_IN_3D;

    r.h = Request::HREQUEST_REFERENCE_XY;
    SK.request.Add(&r);

    r.h = Request::HREQUEST_REFERENCE_YZ;
    SK.request.Add(&r);

    r.h = Request::HREQUEST_REFERENCE_ZX;
    SK.request.Add(&r);

    CreateDefaultDrawingGroup();
}

const SolveSpaceUI::SaveTable SolveSpaceUI::SAVED[] = {
    { 'g',  "Group.h.v",                'x',    &(SS.sv.g.h.v)                },
    { 'g',  "Group.type",               'd',    &(SS.sv.g.type)               },
    { 'g',  "Group.order",              'd',    &(SS.sv.g.order)              },
    { 'g',  "Group.name",               'S',    &(SS.sv.g.name)               },
    { 'g',  "Group.activeWorkplane.v",  'x',    &(SS.sv.g.activeWorkplane.v)  },
    { 'g',  "Group.opA.v",              'x',    &(SS.sv.g.opA.v)              },
    { 'g',  "Group.opB.v",              'x',    &(SS.sv.g.opB.v)              },
    { 'g',  "Group.valA",               'f',    &(SS.sv.g.valA)               },
    { 'g',  "Group.valB",               'f',    &(SS.sv.g.valB)               },
    { 'g',  "Group.valC",               'f',    &(SS.sv.g.valC)               },
    { 'g',  "Group.color",              'c',    &(SS.sv.g.color)              },
    { 'g',  "Group.subtype",            'd',    &(SS.sv.g.subtype)            },
    { 'g',  "Group.skipFirst",          'b',    &(SS.sv.g.skipFirst)          },
    { 'g',  "Group.meshCombine",        'd',    &(SS.sv.g.meshCombine)        },
    { 'g',  "Group.forceToMesh",        'd',    &(SS.sv.g.forceToMesh)        },
    { 'g',  "Group.predef.q.w",         'f',    &(SS.sv.g.predef.q.w)         },
    { 'g',  "Group.predef.q.vx",        'f',    &(SS.sv.g.predef.q.vx)        },
    { 'g',  "Group.predef.q.vy",        'f',    &(SS.sv.g.predef.q.vy)        },
    { 'g',  "Group.predef.q.vz",        'f',    &(SS.sv.g.predef.q.vz)        },
    { 'g',  "Group.predef.origin.v",    'x',    &(SS.sv.g.predef.origin.v)    },
    { 'g',  "Group.predef.entityB.v",   'x',    &(SS.sv.g.predef.entityB.v)   },
    { 'g',  "Group.predef.entityC.v",   'x',    &(SS.sv.g.predef.entityC.v)   },
    { 'g',  "Group.predef.swapUV",      'b',    &(SS.sv.g.predef.swapUV)      },
    { 'g',  "Group.predef.negateU",     'b',    &(SS.sv.g.predef.negateU)     },
    { 'g',  "Group.predef.negateV",     'b',    &(SS.sv.g.predef.negateV)     },
    { 'g',  "Group.visible",            'b',    &(SS.sv.g.visible)            },
    { 'g',  "Group.suppress",           'b',    &(SS.sv.g.suppress)           },
    { 'g',  "Group.relaxConstraints",   'b',    &(SS.sv.g.relaxConstraints)   },
    { 'g',  "Group.allowRedundant",     'b',    &(SS.sv.g.allowRedundant)     },
    { 'g',  "Group.allDimsReference",   'b',    &(SS.sv.g.allDimsReference)   },
    { 'g',  "Group.scale",              'f',    &(SS.sv.g.scale)              },
    { 'g',  "Group.poseMode",           'd',    &(SS.sv.g.poseMode)           },
    { 'g',  "Group.poseS",              'f',    &(SS.sv.g.poseS)              },
    { 'g',  "Group.poseSteps",          'd',    &(SS.sv.g.poseSteps)          },
    { 'g',  "Group.posesTaught",        'd',    &(SS.sv.g.posesTaught)        },
    { 'g',  "Group.poseHideOthers",     'd',    &(SS.sv.g.poseHideOthers)     },
    { 'g',  "Group.hideUnaliased",      'd',    &(SS.sv.g.hideUnaliased)      },
    { 'g',  "Group.pathsShown",         'd',    &(SS.sv.g.pathsShown)         },
    { 'g',  "Group.pathColor",          'd',    &(SS.sv.g.pathColor)          },
    { 'g',  "Group.poseVersion",        'd',    &(SS.sv.g.poseVersion)        },
    { 'g',  "Group.poseTimeB",          'f',    &(SS.sv.g.poseTime[1])        },
    { 'g',  "Group.poseTimeC",          'f',    &(SS.sv.g.poseTime[2])        },
    { 'g',  "Group.poseTimeD",          'f',    &(SS.sv.g.poseTime[3])        },
    { 'g',  "Group.poseTimeE",          'f',    &(SS.sv.g.poseTime[4])        },
    { 'g',  "Group.poseTimeF",          'f',    &(SS.sv.g.poseTime[5])        },
    { 'g',  "Group.poseTimeG",          'f',    &(SS.sv.g.poseTime[6])        },
    { 'g',  "Group.poseTimeH",          'f',    &(SS.sv.g.poseTime[7])        },
    { 'g',  "Group.poseTimeI",          'f',    &(SS.sv.g.poseTime[8])        },
    { 'g',  "Group.poseTimeJ",          'f',    &(SS.sv.g.poseTime[9])        },
    { 'g',  "Group.poseTimeK",          'f',    &(SS.sv.g.poseTime[10])       },
    { 'g',  "Group.poseTimeL",          'f',    &(SS.sv.g.poseTime[11])       },
    { 'g',  "Group.poseTimeM",          'f',    &(SS.sv.g.poseTime[12])       },
    { 'g',  "Group.poseTimeN",          'f',    &(SS.sv.g.poseTime[13])       },
    { 'g',  "Group.poseTimeO",          'f',    &(SS.sv.g.poseTime[14])       },
    { 'g',  "Group.poseTimeP",          'f',    &(SS.sv.g.poseTime[15])       },
    { 'g',  "Group.poseTimeQ",          'f',    &(SS.sv.g.poseTime[16])       },
    { 'g',  "Group.poseTimeR",          'f',    &(SS.sv.g.poseTime[17])       },
    { 'g',  "Group.poseTimeS",          'f',    &(SS.sv.g.poseTime[18])       },
    { 'g',  "Group.poseTimeT",          'f',    &(SS.sv.g.poseTime[19])       },
    { 'g',  "Group.poseAccelB",         'f',    &(SS.sv.g.poseAccel[1])       },
    { 'g',  "Group.poseAccelC",         'f',    &(SS.sv.g.poseAccel[2])       },
    { 'g',  "Group.poseAccelD",         'f',    &(SS.sv.g.poseAccel[3])       },
    { 'g',  "Group.poseAccelE",         'f',    &(SS.sv.g.poseAccel[4])       },
    { 'g',  "Group.poseAccelF",         'f',    &(SS.sv.g.poseAccel[5])       },
    { 'g',  "Group.poseAccelG",         'f',    &(SS.sv.g.poseAccel[6])       },
    { 'g',  "Group.poseAccelH",         'f',    &(SS.sv.g.poseAccel[7])       },
    { 'g',  "Group.poseAccelI",         'f',    &(SS.sv.g.poseAccel[8])       },
    { 'g',  "Group.poseAccelJ",         'f',    &(SS.sv.g.poseAccel[9])       },
    { 'g',  "Group.poseAccelK",         'f',    &(SS.sv.g.poseAccel[10])      },
    { 'g',  "Group.poseAccelL",         'f',    &(SS.sv.g.poseAccel[11])      },
    { 'g',  "Group.poseAccelM",         'f',    &(SS.sv.g.poseAccel[12])      },
    { 'g',  "Group.poseAccelN",         'f',    &(SS.sv.g.poseAccel[13])      },
    { 'g',  "Group.poseAccelO",         'f',    &(SS.sv.g.poseAccel[14])      },
    { 'g',  "Group.poseAccelP",         'f',    &(SS.sv.g.poseAccel[15])      },
    { 'g',  "Group.poseAccelQ",         'f',    &(SS.sv.g.poseAccel[16])      },
    { 'g',  "Group.poseAccelR",         'f',    &(SS.sv.g.poseAccel[17])      },
    { 'g',  "Group.poseAccelS",         'f',    &(SS.sv.g.poseAccel[18])      },
    { 'g',  "Group.poseAccelT",         'f',    &(SS.sv.g.poseAccel[19])      },
    { 'g',  "Group.poseJerkB",          'f',    &(SS.sv.g.poseJerk[1])        },
    { 'g',  "Group.poseJerkC",          'f',    &(SS.sv.g.poseJerk[2])        },
    { 'g',  "Group.poseJerkD",          'f',    &(SS.sv.g.poseJerk[3])        },
    { 'g',  "Group.poseJerkE",          'f',    &(SS.sv.g.poseJerk[4])        },
    { 'g',  "Group.poseJerkF",          'f',    &(SS.sv.g.poseJerk[5])        },
    { 'g',  "Group.poseJerkG",          'f',    &(SS.sv.g.poseJerk[6])        },
    { 'g',  "Group.poseJerkH",          'f',    &(SS.sv.g.poseJerk[7])        },
    { 'g',  "Group.poseJerkI",          'f',    &(SS.sv.g.poseJerk[8])        },
    { 'g',  "Group.poseJerkJ",          'f',    &(SS.sv.g.poseJerk[9])        },
    { 'g',  "Group.poseJerkK",          'f',    &(SS.sv.g.poseJerk[10])       },
    { 'g',  "Group.poseJerkL",          'f',    &(SS.sv.g.poseJerk[11])       },
    { 'g',  "Group.poseJerkM",          'f',    &(SS.sv.g.poseJerk[12])       },
    { 'g',  "Group.poseJerkN",          'f',    &(SS.sv.g.poseJerk[13])       },
    { 'g',  "Group.poseJerkO",          'f',    &(SS.sv.g.poseJerk[14])       },
    { 'g',  "Group.poseJerkP",          'f',    &(SS.sv.g.poseJerk[15])       },
    { 'g',  "Group.poseJerkQ",          'f',    &(SS.sv.g.poseJerk[16])       },
    { 'g',  "Group.poseJerkR",          'f',    &(SS.sv.g.poseJerk[17])       },
    { 'g',  "Group.poseJerkS",          'f',    &(SS.sv.g.poseJerk[18])       },
    { 'g',  "Group.poseJerkT",          'f',    &(SS.sv.g.poseJerk[19])       },
    { 'g',  "Group.poseLawB",           'd',    &(SS.sv.g.poseLaw[1])         },
    { 'g',  "Group.poseLawC",           'd',    &(SS.sv.g.poseLaw[2])         },
    { 'g',  "Group.poseLawD",           'd',    &(SS.sv.g.poseLaw[3])         },
    { 'g',  "Group.poseLawE",           'd',    &(SS.sv.g.poseLaw[4])         },
    { 'g',  "Group.poseLawF",           'd',    &(SS.sv.g.poseLaw[5])         },
    { 'g',  "Group.poseLawG",           'd',    &(SS.sv.g.poseLaw[6])         },
    { 'g',  "Group.poseLawH",           'd',    &(SS.sv.g.poseLaw[7])         },
    { 'g',  "Group.poseLawI",           'd',    &(SS.sv.g.poseLaw[8])         },
    { 'g',  "Group.poseLawJ",           'd',    &(SS.sv.g.poseLaw[9])         },
    { 'g',  "Group.poseLawK",           'd',    &(SS.sv.g.poseLaw[10])        },
    { 'g',  "Group.poseLawL",           'd',    &(SS.sv.g.poseLaw[11])        },
    { 'g',  "Group.poseLawM",           'd',    &(SS.sv.g.poseLaw[12])        },
    { 'g',  "Group.poseLawN",           'd',    &(SS.sv.g.poseLaw[13])        },
    { 'g',  "Group.poseLawO",           'd',    &(SS.sv.g.poseLaw[14])        },
    { 'g',  "Group.poseLawP",           'd',    &(SS.sv.g.poseLaw[15])        },
    { 'g',  "Group.poseLawQ",           'd',    &(SS.sv.g.poseLaw[16])        },
    { 'g',  "Group.poseLawR",           'd',    &(SS.sv.g.poseLaw[17])        },
    { 'g',  "Group.poseLawS",           'd',    &(SS.sv.g.poseLaw[18])        },
    { 'g',  "Group.poseLawT",           'd',    &(SS.sv.g.poseLaw[19])        },
    { 'g',  "Group.poseBlendB",         'f',    &(SS.sv.g.poseBlend[1])       },
    { 'g',  "Group.poseBlendC",         'f',    &(SS.sv.g.poseBlend[2])       },
    { 'g',  "Group.poseBlendD",         'f',    &(SS.sv.g.poseBlend[3])       },
    { 'g',  "Group.poseBlendE",         'f',    &(SS.sv.g.poseBlend[4])       },
    { 'g',  "Group.poseBlendF",         'f',    &(SS.sv.g.poseBlend[5])       },
    { 'g',  "Group.poseBlendG",         'f',    &(SS.sv.g.poseBlend[6])       },
    { 'g',  "Group.poseBlendH",         'f',    &(SS.sv.g.poseBlend[7])       },
    { 'g',  "Group.poseBlendI",         'f',    &(SS.sv.g.poseBlend[8])       },
    { 'g',  "Group.poseBlendJ",         'f',    &(SS.sv.g.poseBlend[9])       },
    { 'g',  "Group.poseBlendK",         'f',    &(SS.sv.g.poseBlend[10])      },
    { 'g',  "Group.poseBlendL",         'f',    &(SS.sv.g.poseBlend[11])      },
    { 'g',  "Group.poseBlendM",         'f',    &(SS.sv.g.poseBlend[12])      },
    { 'g',  "Group.poseBlendN",         'f',    &(SS.sv.g.poseBlend[13])      },
    { 'g',  "Group.poseBlendO",         'f',    &(SS.sv.g.poseBlend[14])      },
    { 'g',  "Group.poseBlendP",         'f',    &(SS.sv.g.poseBlend[15])      },
    { 'g',  "Group.poseBlendQ",         'f',    &(SS.sv.g.poseBlend[16])      },
    { 'g',  "Group.poseBlendR",         'f',    &(SS.sv.g.poseBlend[17])      },
    { 'g',  "Group.poseBlendS",         'f',    &(SS.sv.g.poseBlend[18])      },
    { 'g',  "Group.poseIdA",           'd',    &(SS.sv.g.poseId[0])          },
    { 'g',  "Group.poseLinkA",         'd',    &(SS.sv.g.poseLink[0])        },
    { 'g',  "Group.poseAliasA",        'S',    &(SS.sv.g.poseAlias[0])       },
    { 'g',  "Group.poseIdB",           'd',    &(SS.sv.g.poseId[1])          },
    { 'g',  "Group.poseLinkB",         'd',    &(SS.sv.g.poseLink[1])        },
    { 'g',  "Group.poseAliasB",        'S',    &(SS.sv.g.poseAlias[1])       },
    { 'g',  "Group.poseIdC",           'd',    &(SS.sv.g.poseId[2])          },
    { 'g',  "Group.poseLinkC",         'd',    &(SS.sv.g.poseLink[2])        },
    { 'g',  "Group.poseAliasC",        'S',    &(SS.sv.g.poseAlias[2])       },
    { 'g',  "Group.poseIdD",           'd',    &(SS.sv.g.poseId[3])          },
    { 'g',  "Group.poseLinkD",         'd',    &(SS.sv.g.poseLink[3])        },
    { 'g',  "Group.poseAliasD",        'S',    &(SS.sv.g.poseAlias[3])       },
    { 'g',  "Group.poseIdE",           'd',    &(SS.sv.g.poseId[4])          },
    { 'g',  "Group.poseLinkE",         'd',    &(SS.sv.g.poseLink[4])        },
    { 'g',  "Group.poseAliasE",        'S',    &(SS.sv.g.poseAlias[4])       },
    { 'g',  "Group.poseIdF",           'd',    &(SS.sv.g.poseId[5])          },
    { 'g',  "Group.poseLinkF",         'd',    &(SS.sv.g.poseLink[5])        },
    { 'g',  "Group.poseAliasF",        'S',    &(SS.sv.g.poseAlias[5])       },
    { 'g',  "Group.poseIdG",           'd',    &(SS.sv.g.poseId[6])          },
    { 'g',  "Group.poseLinkG",         'd',    &(SS.sv.g.poseLink[6])        },
    { 'g',  "Group.poseAliasG",        'S',    &(SS.sv.g.poseAlias[6])       },
    { 'g',  "Group.poseIdH",           'd',    &(SS.sv.g.poseId[7])          },
    { 'g',  "Group.poseLinkH",         'd',    &(SS.sv.g.poseLink[7])        },
    { 'g',  "Group.poseAliasH",        'S',    &(SS.sv.g.poseAlias[7])       },
    { 'g',  "Group.poseIdI",           'd',    &(SS.sv.g.poseId[8])          },
    { 'g',  "Group.poseLinkI",         'd',    &(SS.sv.g.poseLink[8])        },
    { 'g',  "Group.poseAliasI",        'S',    &(SS.sv.g.poseAlias[8])       },
    { 'g',  "Group.poseIdJ",           'd',    &(SS.sv.g.poseId[9])          },
    { 'g',  "Group.poseLinkJ",         'd',    &(SS.sv.g.poseLink[9])        },
    { 'g',  "Group.poseAliasJ",        'S',    &(SS.sv.g.poseAlias[9])       },
    { 'g',  "Group.poseIdK",           'd',    &(SS.sv.g.poseId[10])         },
    { 'g',  "Group.poseLinkK",         'd',    &(SS.sv.g.poseLink[10])       },
    { 'g',  "Group.poseAliasK",        'S',    &(SS.sv.g.poseAlias[10])      },
    { 'g',  "Group.poseIdL",           'd',    &(SS.sv.g.poseId[11])         },
    { 'g',  "Group.poseLinkL",         'd',    &(SS.sv.g.poseLink[11])       },
    { 'g',  "Group.poseAliasL",        'S',    &(SS.sv.g.poseAlias[11])      },
    { 'g',  "Group.poseIdM",           'd',    &(SS.sv.g.poseId[12])         },
    { 'g',  "Group.poseLinkM",         'd',    &(SS.sv.g.poseLink[12])       },
    { 'g',  "Group.poseAliasM",        'S',    &(SS.sv.g.poseAlias[12])      },
    { 'g',  "Group.poseIdN",           'd',    &(SS.sv.g.poseId[13])         },
    { 'g',  "Group.poseLinkN",         'd',    &(SS.sv.g.poseLink[13])       },
    { 'g',  "Group.poseAliasN",        'S',    &(SS.sv.g.poseAlias[13])      },
    { 'g',  "Group.poseIdO",           'd',    &(SS.sv.g.poseId[14])         },
    { 'g',  "Group.poseLinkO",         'd',    &(SS.sv.g.poseLink[14])       },
    { 'g',  "Group.poseAliasO",        'S',    &(SS.sv.g.poseAlias[14])      },
    { 'g',  "Group.poseIdP",           'd',    &(SS.sv.g.poseId[15])         },
    { 'g',  "Group.poseLinkP",         'd',    &(SS.sv.g.poseLink[15])       },
    { 'g',  "Group.poseAliasP",        'S',    &(SS.sv.g.poseAlias[15])      },
    { 'g',  "Group.poseIdQ",           'd',    &(SS.sv.g.poseId[16])         },
    { 'g',  "Group.poseLinkQ",         'd',    &(SS.sv.g.poseLink[16])       },
    { 'g',  "Group.poseAliasQ",        'S',    &(SS.sv.g.poseAlias[16])      },
    { 'g',  "Group.poseIdR",           'd',    &(SS.sv.g.poseId[17])         },
    { 'g',  "Group.poseLinkR",         'd',    &(SS.sv.g.poseLink[17])       },
    { 'g',  "Group.poseAliasR",        'S',    &(SS.sv.g.poseAlias[17])      },
    { 'g',  "Group.poseIdS",           'd',    &(SS.sv.g.poseId[18])         },
    { 'g',  "Group.poseLinkS",         'd',    &(SS.sv.g.poseLink[18])       },
    { 'g',  "Group.poseAliasS",        'S',    &(SS.sv.g.poseAlias[18])      },
    { 'g',  "Group.poseIdT",           'd',    &(SS.sv.g.poseId[19])         },
    { 'g',  "Group.poseLinkT",         'd',    &(SS.sv.g.poseLink[19])       },
    { 'g',  "Group.poseAliasT",        'S',    &(SS.sv.g.poseAlias[19])      },
    { 'g',  "Group.poseLockOn",         'd',    &(SS.sv.g.poseLockOn)         },
    { 'g',  "Group.poseLockOff",        'd',    &(SS.sv.g.poseLockOff)        },
    { 'g',  "Group.pointMotionA.point", 'x',    &(SS.sv.g.pointMotion[0].point.v)  },
    { 'g',  "Group.pointMotionA.follow",'d',    &(SS.sv.g.pointMotion[0].follow)   },
    { 'g',  "Group.pointMotionA.speed", 'f',    &(SS.sv.g.pointMotion[0].maxSpeed) },
    { 'g',  "Group.pointMotionA.accel", 'f',    &(SS.sv.g.pointMotion[0].maxAccel) },
    { 'g',  "Group.pointMotionB.point", 'x',    &(SS.sv.g.pointMotion[1].point.v)  },
    { 'g',  "Group.pointMotionB.follow",'d',    &(SS.sv.g.pointMotion[1].follow)   },
    { 'g',  "Group.pointMotionB.speed", 'f',    &(SS.sv.g.pointMotion[1].maxSpeed) },
    { 'g',  "Group.pointMotionB.accel", 'f',    &(SS.sv.g.pointMotion[1].maxAccel) },
    { 'g',  "Group.pointMotionC.point", 'x',    &(SS.sv.g.pointMotion[2].point.v)  },
    { 'g',  "Group.pointMotionC.follow",'d',    &(SS.sv.g.pointMotion[2].follow)   },
    { 'g',  "Group.pointMotionC.speed", 'f',    &(SS.sv.g.pointMotion[2].maxSpeed) },
    { 'g',  "Group.pointMotionC.accel", 'f',    &(SS.sv.g.pointMotion[2].maxAccel) },
    { 'g',  "Group.pointMotionD.point", 'x',    &(SS.sv.g.pointMotion[3].point.v)  },
    { 'g',  "Group.pointMotionD.follow",'d',    &(SS.sv.g.pointMotion[3].follow)   },
    { 'g',  "Group.pointMotionD.speed", 'f',    &(SS.sv.g.pointMotion[3].maxSpeed) },
    { 'g',  "Group.pointMotionD.accel", 'f',    &(SS.sv.g.pointMotion[3].maxAccel) },
    { 'g',  "Group.pointMotionE.point", 'x',    &(SS.sv.g.pointMotion[4].point.v)  },
    { 'g',  "Group.pointMotionE.follow",'d',    &(SS.sv.g.pointMotion[4].follow)   },
    { 'g',  "Group.pointMotionE.speed", 'f',    &(SS.sv.g.pointMotion[4].maxSpeed) },
    { 'g',  "Group.pointMotionE.accel", 'f',    &(SS.sv.g.pointMotion[4].maxAccel) },
    { 'g',  "Group.pointMotionF.point", 'x',    &(SS.sv.g.pointMotion[5].point.v)  },
    { 'g',  "Group.pointMotionF.follow",'d',    &(SS.sv.g.pointMotion[5].follow)   },
    { 'g',  "Group.pointMotionF.speed", 'f',    &(SS.sv.g.pointMotion[5].maxSpeed) },
    { 'g',  "Group.pointMotionF.accel", 'f',    &(SS.sv.g.pointMotion[5].maxAccel) },
    { 'g',  "Group.pointMotionG.point", 'x',    &(SS.sv.g.pointMotion[6].point.v)  },
    { 'g',  "Group.pointMotionG.follow",'d',    &(SS.sv.g.pointMotion[6].follow)   },
    { 'g',  "Group.pointMotionG.speed", 'f',    &(SS.sv.g.pointMotion[6].maxSpeed) },
    { 'g',  "Group.pointMotionG.accel", 'f',    &(SS.sv.g.pointMotion[6].maxAccel) },
    { 'g',  "Group.pointMotionH.point", 'x',    &(SS.sv.g.pointMotion[7].point.v)  },
    { 'g',  "Group.pointMotionH.follow",'d',    &(SS.sv.g.pointMotion[7].follow)   },
    { 'g',  "Group.pointMotionH.speed", 'f',    &(SS.sv.g.pointMotion[7].maxSpeed) },
    { 'g',  "Group.pointMotionH.accel", 'f',    &(SS.sv.g.pointMotion[7].maxAccel) },
    { 'g',  "Group.activeMotionSet",    'd',    &(SS.sv.g.activeMotionSet)         },
    { 'g',  "Group.activeDriveSet",     'd',    &(SS.sv.g.activeDriveSet)          },
    { 'g',  "Group.lastDriveSet",       'd',    &(SS.sv.g.lastDriveSet)            },
    { 'g',  "Group.fixedDrawing",       'd',    &(SS.sv.g.fixedDrawing)            },
    { 'g',  "Group.showPoints",         'd',    &(SS.sv.g.showPoints)              },
    { 'g',  "Group.showNormals",        'd',    &(SS.sv.g.showNormals)             },
    { 'g',  "Group.showConstruction",   'd',    &(SS.sv.g.showConstruction)        },
    { 'g',  "Group.showWorkplanes",     'd',    &(SS.sv.g.showWorkplanes)          },
    { 'g',  "Group.remap",              'M',    &(SS.sv.g.remap)              },
    { 'g',  "Group.impFile",            'i',    NULL                          },
    { 'g',  "Group.impFileRel",         'P',    &(SS.sv.g.linkFile)           },

    { 'p',  "Param.h.v.",               'x',    &(SS.sv.p.h.v)                },
    { 'p',  "Param.val",                'f',    &(SS.sv.p.val)                },

    { 'r',  "Request.h.v",              'x',    &(SS.sv.r.h.v)                },
    { 'r',  "Request.type",             'd',    &(SS.sv.r.type)               },
    { 'r',  "Request.extraPoints",      'd',    &(SS.sv.r.extraPoints)        },
    { 'r',  "Request.workplane.v",      'x',    &(SS.sv.r.workplane.v)        },
    { 'r',  "Request.group.v",          'x',    &(SS.sv.r.group.v)            },
    { 'r',  "Request.construction",     'b',    &(SS.sv.r.construction)       },
    { 'r',  "Request.obstacle",         'd',    &(SS.sv.r.obstacle)           },
    { 'r',  "Request.obstacleClearance", 'f',   &(SS.sv.r.obstacleClearance)  },
    { 'r',  "Request.obstacleGoal",      'f',   &(SS.sv.r.obstacleGoal)       },
    { 'r',  "Request.style",            'x',    &(SS.sv.r.style)              },
    { 'r',  "Request.str",              'S',    &(SS.sv.r.str)                },
    { 'r',  "Request.font",             'S',    &(SS.sv.r.font)               },
    { 'r',  "Request.file",             'P',    &(SS.sv.r.file)               },
    { 'r',  "Request.aspectRatio",      'f',    &(SS.sv.r.aspectRatio)        },

    { 'e',  "Entity.h.v",               'x',    &(SS.sv.e.h.v)                },
    { 'e',  "Entity.type",              'd',    &(SS.sv.e.type)               },
    { 'e',  "Entity.construction",      'b',    &(SS.sv.e.construction)       },
    { 'e',  "Entity.style",             'x',    &(SS.sv.e.style)              },
    { 'e',  "Entity.str",               'S',    &(SS.sv.e.str)                },
    { 'e',  "Entity.font",              'S',    &(SS.sv.e.font)               },
    { 'e',  "Entity.file",              'P',    &(SS.sv.e.file)               },
    { 'e',  "Entity.point[0].v",        'x',    &(SS.sv.e.point[0].v)         },
    { 'e',  "Entity.point[1].v",        'x',    &(SS.sv.e.point[1].v)         },
    { 'e',  "Entity.point[2].v",        'x',    &(SS.sv.e.point[2].v)         },
    { 'e',  "Entity.point[3].v",        'x',    &(SS.sv.e.point[3].v)         },
    { 'e',  "Entity.point[4].v",        'x',    &(SS.sv.e.point[4].v)         },
    { 'e',  "Entity.point[5].v",        'x',    &(SS.sv.e.point[5].v)         },
    { 'e',  "Entity.point[6].v",        'x',    &(SS.sv.e.point[6].v)         },
    { 'e',  "Entity.point[7].v",        'x',    &(SS.sv.e.point[7].v)         },
    { 'e',  "Entity.point[8].v",        'x',    &(SS.sv.e.point[8].v)         },
    { 'e',  "Entity.point[9].v",        'x',    &(SS.sv.e.point[9].v)         },
    { 'e',  "Entity.point[10].v",       'x',    &(SS.sv.e.point[10].v)        },
    { 'e',  "Entity.point[11].v",       'x',    &(SS.sv.e.point[11].v)        },
    { 'e',  "Entity.extraPoints",       'd',    &(SS.sv.e.extraPoints)        },
    { 'e',  "Entity.normal.v",          'x',    &(SS.sv.e.normal.v)           },
    { 'e',  "Entity.distance.v",        'x',    &(SS.sv.e.distance.v)         },
    { 'e',  "Entity.workplane.v",       'x',    &(SS.sv.e.workplane.v)        },
    { 'e',  "Entity.actPoint.x",        'f',    &(SS.sv.e.actPoint.x)         },
    { 'e',  "Entity.actPoint.y",        'f',    &(SS.sv.e.actPoint.y)         },
    { 'e',  "Entity.actPoint.z",        'f',    &(SS.sv.e.actPoint.z)         },
    { 'e',  "Entity.actNormal.w",       'f',    &(SS.sv.e.actNormal.w)        },
    { 'e',  "Entity.actNormal.vx",      'f',    &(SS.sv.e.actNormal.vx)       },
    { 'e',  "Entity.actNormal.vy",      'f',    &(SS.sv.e.actNormal.vy)       },
    { 'e',  "Entity.actNormal.vz",      'f',    &(SS.sv.e.actNormal.vz)       },
    { 'e',  "Entity.actDistance",       'f',    &(SS.sv.e.actDistance)        },
    { 'e',  "Entity.actVisible",        'b',    &(SS.sv.e.actVisible),        },


    { 'c',  "Constraint.h.v",           'x',    &(SS.sv.c.h.v)                },
    { 'c',  "Constraint.type",          'd',    &(SS.sv.c.type)               },
    { 'c',  "Constraint.group.v",       'x',    &(SS.sv.c.group.v)            },
    { 'c',  "Constraint.workplane.v",   'x',    &(SS.sv.c.workplane.v)        },
    { 'c',  "Constraint.valA",          'f',    &(SS.sv.c.valA)               },
    { 'c',  "Constraint.valP.v",        'x',    &(SS.sv.c.valP.v)             },
    { 'c',  "Constraint.ptA.v",         'x',    &(SS.sv.c.ptA.v)              },
    { 'c',  "Constraint.ptB.v",         'x',    &(SS.sv.c.ptB.v)              },
    { 'c',  "Constraint.entityA.v",     'x',    &(SS.sv.c.entityA.v)          },
    { 'c',  "Constraint.entityB.v",     'x',    &(SS.sv.c.entityB.v)          },
    { 'c',  "Constraint.entityC.v",     'x',    &(SS.sv.c.entityC.v)          },
    { 'c',  "Constraint.entityD.v",     'x',    &(SS.sv.c.entityD.v)          },
    { 'c',  "Constraint.other",         'b',    &(SS.sv.c.other)              },
    { 'c',  "Constraint.other2",        'b',    &(SS.sv.c.other2)             },
    { 'c',  "Constraint.reference",     'b',    &(SS.sv.c.reference)          },
    { 'c',  "Constraint.jointAngle",    'd',    &(SS.sv.c.jointAngle)         },
    { 'c',  "Constraint.sense",         'd',    &(SS.sv.c.sense)              },
    { 'c',  "Constraint.jointLeader.v", 'x',    &(SS.sv.c.jointLeader.v)      },
    { 'c',  "Constraint.jointRatio",    'f',    &(SS.sv.c.jointRatio)         },
    { 'c',  "Constraint.jointOffset",   'f',    &(SS.sv.c.jointOffset)        },
    { 'c',  "Constraint.jointPaused",   'd',    &(SS.sv.c.jointPaused)        },
    // A dimension's values in its group's poses, A to T.
    { 'c',  "Constraint.poseA",         'f',    &(SS.sv.c.poseValue[0])       },
    { 'c',  "Constraint.poseB",         'f',    &(SS.sv.c.poseValue[1])       },
    { 'c',  "Constraint.poseC",         'f',    &(SS.sv.c.poseValue[2])       },
    { 'c',  "Constraint.poseD",         'f',    &(SS.sv.c.poseValue[3])       },
    { 'c',  "Constraint.poseE",         'f',    &(SS.sv.c.poseValue[4])       },
    { 'c',  "Constraint.poseF",         'f',    &(SS.sv.c.poseValue[5])       },
    { 'c',  "Constraint.poseG",         'f',    &(SS.sv.c.poseValue[6])       },
    { 'c',  "Constraint.poseH",         'f',    &(SS.sv.c.poseValue[7])       },
    { 'c',  "Constraint.poseI",         'f',    &(SS.sv.c.poseValue[8])       },
    { 'c',  "Constraint.poseJ",         'f',    &(SS.sv.c.poseValue[9])       },
    { 'c',  "Constraint.poseK",         'f',    &(SS.sv.c.poseValue[10])      },
    { 'c',  "Constraint.poseL",         'f',    &(SS.sv.c.poseValue[11])      },
    { 'c',  "Constraint.poseM",         'f',    &(SS.sv.c.poseValue[12])      },
    { 'c',  "Constraint.poseN",         'f',    &(SS.sv.c.poseValue[13])      },
    { 'c',  "Constraint.poseO",         'f',    &(SS.sv.c.poseValue[14])      },
    { 'c',  "Constraint.poseP",         'f',    &(SS.sv.c.poseValue[15])      },
    { 'c',  "Constraint.poseQ",         'f',    &(SS.sv.c.poseValue[16])      },
    { 'c',  "Constraint.poseR",         'f',    &(SS.sv.c.poseValue[17])      },
    { 'c',  "Constraint.poseS",         'f',    &(SS.sv.c.poseValue[18])      },
    { 'c',  "Constraint.poseT",         'f',    &(SS.sv.c.poseValue[19])      },
    { 'c',  "Constraint.poseTaught",    'd',    &(SS.sv.c.poseTaught)         },
    { 'c',  "Constraint.poseFree",      'd',    &(SS.sv.c.poseFree)           },
    { 'c',  "Constraint.poseHeld",      'd',    &(SS.sv.c.poseHeld)           },
    { 'c',  "Constraint.poseDefinesOn", 'd',    &(SS.sv.c.poseDefinesOn)      },
    { 'c',  "Constraint.poseDefinesOff",'d',    &(SS.sv.c.poseDefinesOff)     },
    { 'c',  "Constraint.poseSoftOn",    'd',    &(SS.sv.c.poseSoftOn)         },
    { 'c',  "Constraint.poseSoftOff",   'd',    &(SS.sv.c.poseSoftOff)        },
    { 'c',  "Constraint.reshapesPoses", 'd',    &(SS.sv.c.reshapesPoses)      },
    { 'c',  "Constraint.wholeBody",     'd',    &(SS.sv.c.wholeBody)          },
    { 'c',  "Constraint.wholeBody2",    'd',    &(SS.sv.c.wholeBody2)         },
    { 'c',  "Constraint.maxSpeed",      'f',    &(SS.sv.c.maxSpeed)           },
    { 'c',  "Constraint.maxAccel",      'f',    &(SS.sv.c.maxAccel)           },
    { 'c',  "Constraint.limits",        'd',    &(SS.sv.c.limits)             },
    { 'c',  "Constraint.limitMin",      'f',    &(SS.sv.c.limitMin)           },
    { 'c',  "Constraint.limitMax",      'f',    &(SS.sv.c.limitMax)           },
    { 'c',  "Constraint.watched",       'd',    &(SS.sv.c.watched)            },
    { 'c',  "Constraint.designVar",     'd',    &(SS.sv.c.designVar)          },
    { 'c',  "Constraint.signedValue",   'd',    &(SS.sv.c.signedValue)        },
    { 'c',  "Constraint.uncRepeat",     'f',    &(SS.sv.c.uncRepeat)          },
    { 'c',  "Constraint.uncFixed",      'f',    &(SS.sv.c.uncFixed)           },
    { 'c',  "Constraint.uncUniform",    'd',    &(SS.sv.c.uncUniform)         },
    { 'c',  "Constraint.uncActuated",   'd',    &(SS.sv.c.uncActuated)        },
    { 'c',  "Constraint.poseLocked",    'd',    &(SS.sv.c.poseLocked)         },
    { 'c',  "Constraint.poseAuto",      'd',    &(SS.sv.c.poseAuto)           },
    { 'c',  "Constraint.rigidAcross",   'f',    &(SS.sv.c.rigid[0])           },
    { 'c',  "Constraint.rigidOut",      'f',    &(SS.sv.c.rigid[1])           },
    { 'c',  "Constraint.rigidSpan",     'f',    &(SS.sv.c.rigid[2])           },
    { 'c',  "Constraint.rigidLift",     'f',    &(SS.sv.c.rigid[3])           },
    { 'c',  "Constraint.rigidTangent",  'f',    &(SS.sv.c.rigid[4])           },
    { 'c',  "Constraint.comment",       'S',    &(SS.sv.c.comment)            },
    { 'c',  "Constraint.alias",         'S',    &(SS.sv.c.alias)              },
    { 'c',  "Constraint.disp.offset.x", 'f',    &(SS.sv.c.disp.offset.x)      },
    { 'c',  "Constraint.disp.offset.y", 'f',    &(SS.sv.c.disp.offset.y)      },
    { 'c',  "Constraint.disp.offset.z", 'f',    &(SS.sv.c.disp.offset.z)      },
    { 'c',  "Constraint.disp.style",    'x',    &(SS.sv.c.disp.style)         },

    { 's',  "Style.h.v",                'x',    &(SS.sv.s.h.v)                },
    { 's',  "Style.name",               'S',    &(SS.sv.s.name)               },
    { 's',  "Style.width",              'f',    &(SS.sv.s.width)              },
    { 's',  "Style.widthAs",            'd',    &(SS.sv.s.widthAs)            },
    { 's',  "Style.textHeight",         'f',    &(SS.sv.s.textHeight)         },
    { 's',  "Style.textHeightAs",       'd',    &(SS.sv.s.textHeightAs)       },
    { 's',  "Style.textAngle",          'f',    &(SS.sv.s.textAngle)          },
    { 's',  "Style.textOrigin",         'x',    &(SS.sv.s.textOrigin)         },
    { 's',  "Style.color",              'c',    &(SS.sv.s.color)              },
    { 's',  "Style.fillColor",          'c',    &(SS.sv.s.fillColor)          },
    { 's',  "Style.filled",             'b',    &(SS.sv.s.filled)             },
    { 's',  "Style.visible",            'b',    &(SS.sv.s.visible)            },
    { 's',  "Style.exportable",         'b',    &(SS.sv.s.exportable)         },
    { 's',  "Style.stippleType",        'd',    &(SS.sv.s.stippleType)        },
    { 's',  "Style.stippleScale",       'f',    &(SS.sv.s.stippleScale)       },

    { 0, NULL, 0, NULL }
};

struct SAVEDptr {
    EntityRemap    &M() { return *((EntityRemap *)this); }
    std::string    &S() { return *((std::string *)this); }
    Platform::Path &P() { return *((Platform::Path *)this); }
    bool      &b() { return *((bool *)this); }
    RgbaColor &c() { return *((RgbaColor *)this); }
    int       &d() { return *((int *)this); }
    double    &f() { return *((double *)this); }
    uint32_t  &x() { return *((uint32_t *)this); }
};

// A path as it's written in a file saved there: relative to where it is; or
// empty if it can't be, as from another volume. Expanded first, as is needed
// on Linux when the file was opened with a relative path on the command line;
// dialog->RunModal() in SolveSpaceUI::GetFilenameAndSave converts the file
// name to a full path on Windows but not on GTK.
static Platform::Path SavedPath(const Platform::Path &path, const Platform::Path &filename) {
    return path.Expand(/*fromCurrentDirectory=*/true)
        .RelativeTo(filename.Expand(/*fromCurrentDirectory=*/true).Parent());
}

void SolveSpaceUI::SaveUsingTable(std::string *out, const Platform::Path &filename,
                                  int type) {
    int i;
    for(i = 0; SAVED[i].type != 0; i++) {
        if(SAVED[i].type != type) continue;

        int fmt = SAVED[i].fmt;
        SAVEDptr *p = (SAVEDptr *)SAVED[i].ptr;
        // Any items that aren't specified are assumed to be zero
        if(fmt == 'S' && p->S().empty())          continue;
        if(fmt == 'P' && p->P().IsEmpty())        continue;
        if(fmt == 'd' && p->d() == 0)             continue;
        if(fmt == 'f' && EXACT(p->f() == 0.0))    continue;
        if(fmt == 'x' && p->x() == 0)             continue;
        if(fmt == 'i')                            continue;

        *out += SAVED[i].desc;
        *out += '=';
        switch(fmt) {
            case 'S': *out += p->S();                                    break;
            case 'b': *out += p->b() ? '1' : '0';                        break;
            case 'c': ssappendf(out, "%08x",  p->c().ToPackedInt());     break;
            case 'd': ssappendf(out, "%d",    p->d());                   break;
            case 'f': AppendFixed(out, p->f(), 20);                      break;
            case 'x': ssappendf(out, "%08x",  p->x());                   break;

            case 'P': {
                // Saved nowhere, as a fingerprint's made: in full, as it is.
                if(filename.IsEmpty()) {
                    *out += p->P().Expand(/*fromCurrentDirectory=*/true).raw;
                    break;
                }
                Platform::Path relativePath = SavedPath(p->P(), filename);
                ssassert(!relativePath.IsEmpty(), "Cannot relativize path");
                *out += relativePath.ToPortable();
                break;
            }

            case 'M': {
                *out += "{\n";
                // Sort the mapping, since EntityMap is not deterministic.
                std::vector<std::pair<EntityKey, EntityId>> sorted(p->M().begin(), p->M().end());
                std::sort(sorted.begin(), sorted.end(),
                    [](std::pair<EntityKey, EntityId> &a, std::pair<EntityKey, EntityId> &b) {
                        return a.second.v < b.second.v;
                    });
                for(const auto &it : sorted) {
                    ssappendf(out, "    %d %08x %d\n",
                              (int)it.second.v, it.first.input.v, it.first.copyNumber);
                }
                *out += "}";
                break;
            }

            case 'i': break;

            default: ssassert(false, "Unexpected value format");
        }
        *out += '\n';
    }
}

// A group into sv.g, as it's saved; but without its motion sets, its poses'
// configurations and its drive sets, which are saved after it, and are much
// to copy, set aside and put back.
static void KeepSavedOfGroup(Group &g) {
    SetAside<std::vector<Group::MotionSet>> sets(g.motionSets);
    SetAside<std::vector<Group::DriveSet>> drives(g.driveSets);
    SetAside<Group::Config[Group::MAX_POSES]> configs(g.poseConfig);
    SS.sv.g = g;
}

bool SolveSpaceUI::SaveToText(const Platform::Path &filename, bool autosave,
                              std::string *text) {
    // Not with a freedom being shaken, where it's been moved to.
    SettleFreedomShake();
    // An autosave is only loaded as the sketch, not linked, and what's made
    // on loading isn't read but made again: the entities, and the mesh or
    // shell. So it's saved without them; and isn't made again first, unless
    // something waits to be, without which what's saved wouldn't be what is.
    bool waiting = scheduledGenerateAll;
    for(Group &g : SK.group) waiting = waiting || !g.clean;
    if(!autosave || waiting) {
        // Make sure all the entities are regenerated up to date, since they will be exported.
        SS.ScheduleShowTW();
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    }

    // What's linked, and the images shown, are written relative to where it's
    // saved, so from the same volume.
    if(!filename.IsEmpty()) {
        for(Group &g : SK.group) {
            if(g.linkFile.IsEmpty() || !SavedPath(g.linkFile, filename).IsEmpty()) continue;
            Error("This sketch links the sketch '%s'; it can only be saved "
                  "on the same volume.", g.linkFile.raw.c_str());
            return false;
        }
        auto shown = [&](const Platform::Path &image) {
            if(image.IsEmpty() || !SavedPath(image, filename).IsEmpty()) return true;
            Error("This sketch shows the image '%s'; it can only be saved "
                  "on the same volume.", image.raw.c_str());
            return false;
        };
        for(Request &r : SK.request) {
            if(!shown(r.file)) return false;
        }
        for(Entity &e : SK.entity) {
            if(autosave) break;
            if(!shown(e.file)) return false;
        }
    }

    std::string &out = *text;
    out.clear();
    out += VERSION_STRING "\n\n\n";

    int i, j;
    // Each group's own motion, among its motion sets, as it is.
    for(auto &g : SK.group) KeepActiveMotionSet(&g);
    for(auto &g : SK.group) {
        KeepSavedOfGroup(g);
        // The poses' numbers only matter to what's linked by them, and to the
        // pins at them; without either, they're numbered again as they're
        // loaded, so older versions can read what's saved.
        bool linked = !g.posePins.empty();
        for(int i = 0; i < Group::MAX_POSES; i++) linked = linked || (g.poseLink[i] != 0);
        if(!linked) {
            for(int i = 0; i < Group::MAX_POSES; i++) sv.g.poseId[i] = 0;
        }
        SaveUsingTable(&out, filename, 'g');
        out += "AddGroup\n\n";
    }

    for(auto &p : SK.param) {
        sv.p = p;
        SaveUsingTable(&out, filename, 'p');
        out += "AddParam\n\n";
    }

    for(auto &r : SK.request) {
        sv.r = r;
        SaveUsingTable(&out, filename, 'r');
        out += "AddRequest\n\n";
    }

    for(auto &e : SK.entity) {
        if(autosave) break;
        e.CalculateNumerical(/*forExport=*/true);
        sv.e = e;
        SaveUsingTable(&out, filename, 'e');
        out += "AddEntity\n\n";
    }

    for(auto &c : SK.constraint) {
        // Not what an obstacle keeps by itself, which is made again from it.
        if(c.IsObstacleRule()) continue;
        sv.c = c;
        SaveUsingTable(&out, filename, 'c');
        out += "AddConstraint\n\n";
    }

    for(auto &s : SK.style) {
        sv.s = s;
        if(sv.s.h.v >= Style::FIRST_CUSTOM) {
            SaveUsingTable(&out, filename, 's');
            out += "AddStyle\n\n";
        }
    }

    SaveMotionSets(&out);
    SavePoseConfigs(&out);
    SaveDriveSets(&out);

    // A group will have either a mesh or a shell, but not both; but the code
    // to print either of those just does nothing if the mesh/shell is empty.
    // An autosave has neither, as if both were.

    Group *g = SK.GetGroup(*SK.groupOrder.Last());
    SMesh noMesh = {};
    SShell noShell = {};
    SMesh *m = autosave ? &noMesh : &g->runningMesh;
    for(i = 0; i < m->l.n; i++) {
        STriangle *tr = &(m->l[i]);
        ssappendf(&out, "Triangle %08x %08x "
                  "%.20f %.20f %.20f  %.20f %.20f %.20f  %.20f %.20f %.20f\n",
            tr->meta.face, tr->meta.color.ToPackedInt(),
            CO(tr->a), CO(tr->b), CO(tr->c));
    }

    SShell *s = autosave ? &noShell : &g->runningShell;
    for(SSurface &srf : s->surface) {
        ssappendf(&out, "Surface %08x %08x %08x %d %d\n",
            srf.h.v, srf.color.ToPackedInt(), srf.face, srf.degm, srf.degn);
        for(i = 0; i <= srf.degm; i++) {
            for(j = 0; j <= srf.degn; j++) {
                ssappendf(&out, "SCtrl %d %d %.20f %.20f %.20f Weight %20.20f\n",
                    i, j, CO(srf.ctrl[i][j]), srf.weight[i][j]);
            }
        }

        STrimBy *stb;
        for(stb = srf.trim.First(); stb; stb = srf.trim.NextAfter(stb)) {
            ssappendf(&out, "TrimBy %08x %d %.20f %.20f %.20f  %.20f %.20f %.20f\n",
                stb->curve.v, stb->backwards ? 1 : 0,
                CO(stb->start), CO(stb->finish));
        }

        out += "AddSurface\n";
    }
    for(SCurve &sc : s->curve) {
        ssappendf(&out, "Curve %08x %d %d %08x %08x\n",
            sc.h.v,
            sc.isExact ? 1 : 0, sc.exact.deg,
            sc.surfA.v, sc.surfB.v);

        if(sc.isExact) {
            for(i = 0; i <= sc.exact.deg; i++) {
                ssappendf(&out, "CCtrl %d %.20f %.20f %.20f Weight %.20f\n",
                    i, CO(sc.exact.ctrl[i]), sc.exact.weight[i]);
            }
        }
        SCurvePt *scpt;
        for(scpt = sc.pts.First(); scpt; scpt = sc.pts.NextAfter(scpt)) {
            ssappendf(&out, "CurvePt %d %.20f %.20f %.20f\n",
                scpt->vertex ? 1 : 0, CO(scpt->p));
        }

        out += "AddCurve\n";
    }

    return true;
}

// Written all at once, as it's made in memory first: into a file of its own
// beside it, which then takes its place, so that one that can't be written
// whole, as onto a full disk, leaves what was there as it was. Through a link,
// to what it leads to.
static bool WriteSaved(const Platform::Path &filename, const std::string &text) {
    Platform::Path target = Platform::FileLinkedTo(filename), temporary;
    FILE *f = NULL;
    for(int i = 0; i < 100; i++) {
        temporary = Platform::Path::From(target.raw + ssprintf(".%d.tmp", i));
        f = Platform::CreateNewFile(temporary);
        if(f || !Platform::PathExists(temporary)) break;
    }
    bool written = f && fwrite(text.data(), 1, text.size(), f) == text.size();
    if(f && fflush(f) != 0) written = false;
    if(f && fclose(f) != 0) written = false;
    if(written && !Platform::MoveFileOver(temporary, target)) {
        // Or, where it can't be replaced, as while another program has it
        // open, written over, as it always was; and if that fails part way,
        // what was to be written is left beside it.
        FILE *over = OpenFile(target, "wb");
        written = over && fwrite(text.data(), 1, text.size(), over) == text.size();
        if(over && fclose(over) != 0) written = false;
        if(over && !written) {
            Error("Couldn't write to file '%s'; what was to be written is in '%s'",
                  filename.raw.c_str(), temporary.raw.c_str());
            return false;
        }
        if(written) Platform::RemoveFile(temporary);
    }
    if(!written) {
        if(f) Platform::RemoveFile(temporary);
        Error("Couldn't write to file '%s'", filename.raw.c_str());
    }
    return written;
}

bool SolveSpaceUI::SaveToFile(const Platform::Path &filename, bool autosave) {
    std::string text;
    return SaveToText(filename, autosave, &text) && WriteSaved(filename, text);
}

// Just these entities, as numbers, and the styles they're drawn in: a file to
// link, as a part is, that's only them.
bool SolveSpaceUI::SaveEntitiesToFile(const Platform::Path &filename,
                                      const std::vector<Entity> &entities) {
    std::string out = VERSION_STRING "\n\n\n";
    std::set<uint32_t> styles;
    for(const Entity &e : entities) {
        sv.e = e;
        SaveUsingTable(&out, filename, 'e');
        out += "AddEntity\n\n";
        if(e.style.v >= Style::FIRST_CUSTOM) styles.insert(e.style.v);
    }
    for(uint32_t v : styles) {
        Style *s = SK.style.FindByIdNoOops(hStyle{ v });
        if(!s) continue;
        sv.s = *s;
        SaveUsingTable(&out, filename, 's');
        out += "AddStyle\n\n";
    }
    return WriteSaved(filename, out);
}

// The table's entry by name, found without comparing it with every name
// before it, as there are hundreds; or -1.
static int SavedIndex(const char *key) {
    struct NameHash {
        size_t operator()(const char *s) const {
            size_t h = 2166136261u;
            for(; *s; s++) h = (h ^ (unsigned char)*s) * 16777619u;
            return h;
        }
    };
    struct NameEqual {
        bool operator()(const char *a, const char *b) const { return strcmp(a, b) == 0; }
    };
    static const std::unordered_map<const char *, int, NameHash, NameEqual> byName = []() {
        std::unordered_map<const char *, int, NameHash, NameEqual> m;
        const SolveSpaceUI::SaveTable *saved = SolveSpaceUI::SAVED;
        for(int i = 0; saved[i].type != 0; i++) m.insert({ saved[i].desc, i });
        return m;
    }();
    auto found = byName.find(key);
    return (found == byName.end()) ? -1 : found->second;
}

// What's being loaded, before any of its lines are read.
static void SavedAsIfNone() {
    SS.sv = {};
    SS.sv.g.scale = 1; // default is 1, not 0; so legacy files need this
    Style::FillDefaultStyle(&SS.sv.s);
}

char SolveSpaceUI::SavedFormat(const char *key, bool *absentIsZero) {
    // Of each number, as it is before any line's been read.
    static const std::vector<bool> zero = []() {
        auto was = SS.sv;
        SavedAsIfNone();
        std::vector<bool> zero;
        for(int i = 0; SAVED[i].type != 0; i++) {
            zero.push_back(SAVED[i].fmt != 'f' || ((SAVEDptr *)SAVED[i].ptr)->f() == 0);
        }
        SS.sv = was;
        return zero;
    }();
    int i = SavedIndex(key);
    if(i < 0) return 0;
    *absentIsZero = zero[i];
    return SAVED[i].fmt;
}

bool SolveSpaceUI::LoadUsingTable(const Platform::Path &filename, char *key, char *val) {
    int i = SavedIndex(key);
    if(i < 0) return false;
    SAVEDptr *p = (SAVEDptr *)SAVED[i].ptr;
    unsigned int u = 0;
    switch(SAVED[i].fmt) {
        case 'S': p->S() = val;                     break;
        case 'b': p->b() = (atoi(val) != 0);        break;
        case 'd': p->d() = atoi(val);               break;
        case 'f': p->f() = atof(val);               break;
        case 'x': sscanf(val, "%x", &u); p->x()= u; break;

        case 'P': {
            Platform::Path path = Platform::Path::FromPortable(val);
            if(!path.IsEmpty()) {
                p->P() = filename.Parent().Join(path).Expand();
            }
            break;
        }

        case 'c':
            sscanf(val, "%x", &u);
            p->c() = RgbaColor::FromPackedInt(u);
            break;

        case 'M': {
            p->M().clear();
            for(;;) {
                EntityKey ek;
                EntityId ei;
                char line2[1024];
                if (fgets(line2, (int)sizeof(line2), fh) == NULL)
                    break;
                if(sscanf(line2, "%d %x %d", &(ei.v), &(ek.input.v),
                                             &(ek.copyNumber)) == 3) {
                    if(ei.v == Entity::NO_ENTITY.v) {
                        // Commit bd84bc1a mistakenly introduced code that would remap
                        // some entities to NO_ENTITY. This was fixed in commit bd84bc1a,
                        // but files created meanwhile are corrupt, and can cause crashes.
                        //
                        // To fix this, we skip any such remaps when loading; they will be
                        // recreated on the next regeneration. Any resulting orphans will
                        // be pruned in the usual way, recovering to a well-defined state.
                        continue;
                    }
                    p->M().insert({ ek, ei });
                } else {
                    break;
                }
            }
            break;
        }

        case 'i': break;

        default: ssassert(false, "Unexpected value format");
    }
    return true;
}

// A line that a newer version may write, of a kind this one doesn't know: a
// value, key=value, or an Add marker, as AddGroup, each name all letters,
// digits, and dots. To be skipped, not taken for a corrupt file.
static bool LooksLikeNewerData(const char *line) {
    const char *e = strchr(line, '=');
    const char *end = e ? e : line + strlen(line);
    if(end == line) return false;
    for(const char *c = line; c < end; c++) {
        if(!isalnum((unsigned char)*c) && *c != '.' && *c != '_') return false;
    }
    return e != NULL || (StrStartsWith(line, "Add") && strlen(line) > 3 &&
                         isupper((unsigned char)line[3]));
}

bool SolveSpaceUI::LoadFromFile(const Platform::Path &filename, bool canCancel) {
    bool fileIsEmpty = true;
    allConsistent = false;
    // Nothing found of the bodies of another sketch's moves.
    poseBodies.clear();
    // Nor of what was found walking another sketch's moves.
    ForgetPoseWalk();
    fileLoadError = false;
    fileLoadUnknown = 0;

    fh = OpenFile(filename, "rb");
    if(!fh) {
        Error("Couldn't read from file '%s'", filename.raw.c_str());
        return false;
    }

    ClearExisting();

    SavedAsIfNone();

    char line[1024];
    while(fgets(line, (int)sizeof(line), fh)) {
        char *s = strchr(line, '\n');
        if(s) *s = '\0';
        // We should never get files with \r characters in them, but mailers
        // will sometimes mangle attachments.
        s = strchr(line, '\r');
        if(s) *s = '\0';

        if(*line == '\0') continue;

        fileIsEmpty = false;

        // The groups' motion sets, after everything they're of; and where
        // everything is at their poses; and their drive sets.
        bool poseConfig = StrStartsWith(line, "PoseConfig.");
        bool driveSet = StrStartsWith(line, "DriveSet.") || strcmp(line, "AddDriveSet") == 0;
        if(poseConfig || driveSet || StrStartsWith(line, "MotionSet.") ||
           strcmp(line, "AddMotionSet") == 0) {
            bool unknown = false;
            if(!(poseConfig ? LoadPoseConfigLine(line, &unknown) :
                 driveSet   ? LoadDriveSetLine(line, &unknown)
                            : LoadMotionSetLine(line, &unknown))) {
                if(unknown) {
                    fileLoadUnknown++;
                } else {
                    fileLoadError = true;
                }
            }
            continue;
        }

        // What a newer version writes that this one doesn't know is skipped.
        bool newer = LooksLikeNewerData(line);
        char *e = strchr(line, '=');
        if(e) {
            *e = '\0';
            char *key = line, *val = e+1;
            if(!LoadUsingTable(filename, key, val)) {
                if(newer) {
                    fileLoadUnknown++;
                } else {
                    fileLoadError = true;
                }
            }
        } else if(strcmp(line, "AddGroup")==0) {
            // legacy files have a spurious dependency between linked groups
            // and their parent groups, remove
            if(sv.g.type == Group::Type::LINKED)
                sv.g.opA.v = 0;

            SK.group.Add(&(sv.g));
            sv.g = {};
            sv.g.scale = 1; // default is 1, not 0; so legacy files need this
        } else if(strcmp(line, "AddParam")==0) {
            // params are regenerated, but we want to preload the values
            // for initial guesses
            SK.param.Add(&(sv.p));
            sv.p = {};
        } else if(strcmp(line, "AddEntity")==0) {
            // entities are regenerated
        } else if(strcmp(line, "AddRequest")==0) {
            SK.request.Add(&(sv.r));
            sv.r = {};
        } else if(strcmp(line, "AddConstraint")==0) {
            // Poses from before a move could be driven by some dimensions and
            // not others were driven by all but the reference dimensions.
            if(sv.c.poseTaught != 0 && !(sv.c.poseFree & 1)) {
                sv.c.poseFree = (sv.c.reference ? (1 << Group::MAX_POSES) - 1 : 0) | 1;
            }
            // And from before whether one that doesn't drive a move is held
            // or free during it could be chosen for each move: it was free,
            // or later, free if it was a reference, and held if not. And, from
            // before either, one driving every move with the same value in
            // every pose, like the length of a link, which was the structure,
            // is held instead, which makes the same moves; but not a joint.
            if(sv.c.poseTaught != 0) {
                const int mask = (1 << Group::MAX_POSES) - 1;
                sv.c.poseFree &= mask;
                Group *g = SK.group.FindByIdNoOops(sv.c.group);
                int n = g ? g->PoseCount() : 0, all = (1 << n) - 1,
                    version = g ? g->poseVersion : 2;
                if(version < 1) sv.c.poseHeld = 0;
                if(version == 1) sv.c.poseHeld = sv.c.reference ? 0 : (sv.c.poseFree & mask & ~1);
                bool joint = sv.c.type == Constraint::Type::ANGLE && sv.c.jointAngle != 0;
                if(version < 2 && n >= 2 && (sv.c.poseTaught & all) == all && !joint &&
                   !(sv.c.poseFree & all & ~1)) {
                    bool same = true;
                    for(int i = 1; i < n; i++) {
                        if(fabs(sv.c.poseValue[i] - sv.c.poseValue[0]) >
                           1e-9 * max(1.0, fabs(sv.c.poseValue[0]))) same = false;
                    }
                    if(same) {
                        sv.c.poseFree |= all;
                        sv.c.poseHeld |= all & ~1;
                    }
                }
            }
            SK.constraint.Add(&(sv.c));
            sv.c = {};
        } else if(strcmp(line, "AddStyle")==0) {
            SK.style.Add(&(sv.s));
            sv.s = {};
            Style::FillDefaultStyle(&sv.s);
        } else if(strcmp(line, VERSION_STRING)==0) {
            // do nothing, version string
        } else if(StrStartsWith(line, "Triangle ")      ||
                  StrStartsWith(line, "Surface ")       ||
                  StrStartsWith(line, "SCtrl ")         ||
                  StrStartsWith(line, "TrimBy ")        ||
                  StrStartsWith(line, "Curve ")         ||
                  StrStartsWith(line, "CCtrl ")         ||
                  StrStartsWith(line, "CurvePt ")       ||
                  strcmp(line, "AddSurface")==0         ||
                  strcmp(line, "AddCurve")==0)
        {
            // ignore the mesh or shell, since we regenerate that
        } else if(newer) {
            fileLoadUnknown++;
        } else {
            fileLoadError = true;
        }
    }

    fclose(fh);

    for(Group &g : SK.group) {
        int sets = (int)g.motionSets.size();
        if(g.activeMotionSet < 0 || g.activeMotionSet >= max(1, sets)) g.activeMotionSet = 0;
        int drives = (int)g.driveSets.size();
        if(g.activeDriveSet < 0 || g.activeDriveSet > drives) g.activeDriveSet = 0;
        if(g.lastDriveSet < 0 || g.lastDriveSet > drives) g.lastDriveSet = 0;
    }

    if(fileIsEmpty) {
        Error(_("The file is empty. It may be corrupt."));
        NewFile();
    }

    if(fileLoadError) {
        Error(_("Unrecognized data in file. This file may be corrupt, or "
                "from a newer version of the program."));
        // At least leave the program in a non-crashing state.
        if(SK.group.IsEmpty()) {
            NewFile();
        }
    } else if(fileLoadUnknown > 0) {
        Message(_("This file has %d lines that this version of SolveSpace doesn't know, "
                  "probably written by a newer version. They were skipped, and the rest "
                  "was loaded. Saving the file from this version will leave them out."),
                fileLoadUnknown);
    }
    if(!ReloadAllLinked(filename, canCancel)) {
        return false;
    }
    UpgradeLegacyData();
    // Whose poses are now as above.
    for(Group &g : SK.group) {
        if(g.posesTaught) g.poseVersion = 2;
        // And each pose numbered, as those from before poses were weren't.
        g.EnsurePoseIds();
    }

    return true;
}

void SolveSpaceUI::UpgradeLegacyData() {
    for(Request &r : SK.request) {
        switch(r.type) {
            // TTF text requests saved in versions prior to 3.0 only have two
            // reference points (origin and origin plus v); version 3.0 adds two
            // more points, and if we don't do anything, then they will appear
            // at workplane origin, and the solver will mess up the sketch if
            // it is not fully constrained.
            case Request::Type::TTF_TEXT: {
                EntityList entity = {};
                ParamList  param = {};
                r.Generate(&entity, &param);

                // If we didn't load all of the entities and params that this
                // request would generate, then add them now, so that we can
                // force them to their appropriate positions.
                for(Param &p : param) {
                    if(SK.param.FindByIdNoOops(p.h) != NULL) continue;
                    SK.param.Add(&p);
                }
                bool allPointsExist = true;
                for(Entity &e : entity) {
                    if(SK.entity.FindByIdNoOops(e.h) != NULL) continue;
                    SK.entity.Add(&e);
                    allPointsExist = false;
                }

                if(!allPointsExist) {
                    Entity *text = entity.FindById(r.h.entity(0));
                    Entity *b = entity.FindById(text->point[2]);
                    Entity *c = entity.FindById(text->point[3]);
                    ExprVector bex, cex;
                    text->RectGetPointsExprs(&bex, &cex);
                    b->PointForceParamTo(bex.Eval());
                    c->PointForceParamTo(cex.Eval());
                }
                entity.Clear();
                param.Clear();
                break;
            }

            default:
                break;
        }
    }

    // Constraints saved in versions prior to 3.0 never had any params;
    // version 3.0 introduced params to constraints to avoid the hairy ball problem,
    // so force them where they belong.
    ParamList oldParam = {};
    SK.param.DeepCopyInto(&oldParam);

    auto AllParamsExistFor = [&](Constraint &c) {
        ParamList param = {};
        c.Generate(&param);
        bool allParamsExist = true;
        for(Param &p : param) {
            if(oldParam.FindByIdNoOops(p.h) != NULL) continue;
            allParamsExist = false;
            break;
        }
        param.Clear();
        return allParamsExist;
    };

    // Which needs the sketch made, to find where they belong; so it's made
    // only if one hasn't them, as one saved by this version never doesn't.
    bool upgrade = false;
    for(Constraint &c : SK.constraint) {
        switch(c.type) {
            case Constraint::Type::PT_ON_LINE:
            case Constraint::Type::CUBIC_LINE_TANGENT:
            case Constraint::Type::SAME_ORIENTATION:
            case Constraint::Type::PARALLEL:
                upgrade = upgrade || !AllParamsExistFor(c);
                break;

            default:
                break;
        }
    }
    if(!upgrade) {
        oldParam.Clear();
        return;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::REGEN);

    for(Constraint &c : SK.constraint) {
        switch(c.type) {
            case Constraint::Type::PT_ON_LINE: {
                if(AllParamsExistFor(c)) continue;

                EntityBase *eln = SK.GetEntity(c.entityA);
                EntityBase *ea = SK.GetEntity(eln->point[0]);
                EntityBase *eb = SK.GetEntity(eln->point[1]);
                EntityBase *ep = SK.GetEntity(c.ptA);

                ExprVector exp = ep->PointGetExprsInWorkplane(c.workplane);
                ExprVector exa = ea->PointGetExprsInWorkplane(c.workplane);
                ExprVector exb = eb->PointGetExprsInWorkplane(c.workplane);
                ExprVector exba = exb.Minus(exa);
                Param *p = SK.GetParam(c.h.param(0));
                p->val = exba.Dot(exp.Minus(exa))->Eval() / exba.Dot(exba)->Eval();
                break;
            }

            case Constraint::Type::CUBIC_LINE_TANGENT: {
                if(AllParamsExistFor(c)) continue;

                EntityBase *cubic = SK.GetEntity(c.entityA);
                EntityBase *line  = SK.GetEntity(c.entityB);

                ExprVector a;
                if(c.other) {
                    a = cubic->CubicGetFinishTangentExprs();
                } else {
                    a = cubic->CubicGetStartTangentExprs();
                }

                ExprVector b = line->VectorGetExprs();

                Param *param = SK.GetParam(c.h.param(0));
                param->val = a.Dot(b)->Eval() / b.Dot(b)->Eval();
                break;
            }

            case Constraint::Type::SAME_ORIENTATION: {
                if(AllParamsExistFor(c)) continue;

                EntityBase *an = SK.GetEntity(c.entityA);
                EntityBase *bn = SK.GetEntity(c.entityB);

                ExprVector a = an->NormalExprsN();
                ExprVector b = bn->NormalExprsN();

                Param *param = SK.GetParam(c.h.param(0));
                param->val = a.Dot(b)->Eval() / b.Dot(b)->Eval();
                break;
            }

            case Constraint::Type::PARALLEL: {
                if(AllParamsExistFor(c)) continue;

                EntityBase *ea = SK.GetEntity(c.entityA),
                           *eb = SK.GetEntity(c.entityB);
                ExprVector a = ea->VectorGetExprsInWorkplane(c.workplane);
                ExprVector b = eb->VectorGetExprsInWorkplane(c.workplane);

                Param *param = SK.GetParam(c.h.param(0));
                param->val = a.Dot(b)->Eval() / b.Dot(b)->Eval();
                break;
            }

            default:
                break;
        }
    }
    oldParam.Clear();
}

bool SolveSpaceUI::LoadEntitiesFromFile(const Platform::Path &filename, EntityList *le,
                                        SMesh *m, SShell *sh, std::vector<Style> *styles)
{
    if(strcmp(filename.Extension().c_str(), "emn")==0) {
        return LinkIDF(filename, le, m, sh);
    } else if(strcmp(filename.Extension().c_str(), "EMN")==0) {
        return LinkIDF(filename, le, m, sh);
    } else if(strcmp(filename.Extension().c_str(), "stl")==0) {
        return LinkStl(filename, le, m, sh);    
    } else if(strcmp(filename.Extension().c_str(), "STL")==0) {
        return LinkStl(filename, le, m, sh);    
    } else {
        return LoadEntitiesFromSlvs(filename, le, m, sh, styles);
    }
}

bool SolveSpaceUI::LoadEntitiesFromSlvs(const Platform::Path &filename, EntityList *le,
                                        SMesh *m, SShell *sh, std::vector<Style> *styles)
{
    SSurface srf = {};
    SCurve crv = {};

    fh = OpenFile(filename, "rb");
    if(!fh) return false;

    le->Clear();
    sv = {};

    char line[1024];
    while(fgets(line, (int)sizeof(line), fh)) {
        char *s = strchr(line, '\n');
        if(s) *s = '\0';
        // We should never get files with \r characters in them, but mailers
        // will sometimes mangle attachments.
        s = strchr(line, '\r');
        if(s) *s = '\0';

        if(*line == '\0') continue;

        // A linked sketch's motion sets and drive sets aren't anything to
        // this one.
        if(StrStartsWith(line, "MotionSet.") || strcmp(line, "AddMotionSet") == 0) continue;
        if(StrStartsWith(line, "DriveSet.") || strcmp(line, "AddDriveSet") == 0) continue;

        char *e = strchr(line, '=');
        if(e) {
            *e = '\0';
            char *key = line, *val = e+1;
            LoadUsingTable(filename, key, val);
        } else if(strcmp(line, "AddGroup")==0) {
            // These get allocated whether we want them or not.
            sv.g.remap.clear();
        } else if(strcmp(line, "AddParam")==0) {

        } else if(strcmp(line, "AddEntity")==0) {
            le->Add(&(sv.e));
            sv.e = {};
        } else if(strcmp(line, "AddRequest")==0) {

        } else if(strcmp(line, "AddConstraint")==0) {

        } else if(strcmp(line, "AddStyle")==0) {
            // Linked file contains a style that we don't have yet,
            // so import it.
            if(styles) styles->push_back(sv.s);
            if (SK.style.FindByIdNoOops(sv.s.h) == nullptr) {
                SK.style.Add(&(sv.s));
            }
            sv.s = {};
            Style::FillDefaultStyle(&sv.s);
        } else if(strcmp(line, VERSION_STRING)==0) {

        } else if(StrStartsWith(line, "Triangle ")) {
            STriangle tr = {};
            unsigned int rgba = 0;
            if(sscanf(line, "Triangle %x %x  "
                             "%lf %lf %lf  %lf %lf %lf  %lf %lf %lf",
                &(tr.meta.face), &rgba,
                &(tr.a.x), &(tr.a.y), &(tr.a.z),
                &(tr.b.x), &(tr.b.y), &(tr.b.z),
                &(tr.c.x), &(tr.c.y), &(tr.c.z)) != 11) {
                ssassert(false, "Unexpected Triangle format");
            }
            tr.meta.color = RgbaColor::FromPackedInt((uint32_t)rgba);
            m->AddTriangle(&tr);
        } else if(StrStartsWith(line, "Surface ")) {
            unsigned int rgba = 0;
            if(sscanf(line, "Surface %x %x %x %d %d",
                &(srf.h.v), &rgba, &(srf.face),
                &(srf.degm), &(srf.degn)) != 5) {
                ssassert(false, "Unexpected Surface format");
            }
            srf.color = RgbaColor::FromPackedInt((uint32_t)rgba);
        } else if(StrStartsWith(line, "SCtrl ")) {
            int i, j;
            Vector c;
            double w;
            if(sscanf(line, "SCtrl %d %d %lf %lf %lf Weight %lf",
                                &i, &j, &(c.x), &(c.y), &(c.z), &w) != 6)
            {
                ssassert(false, "Unexpected SCtrl format");
            }
            srf.ctrl[i][j] = c;
            srf.weight[i][j] = w;
        } else if(StrStartsWith(line, "TrimBy ")) {
            STrimBy stb = {};
            int backwards;
            if(sscanf(line, "TrimBy %x %d  %lf %lf %lf  %lf %lf %lf",
                &(stb.curve.v), &backwards,
                &(stb.start.x), &(stb.start.y), &(stb.start.z),
                &(stb.finish.x), &(stb.finish.y), &(stb.finish.z)) != 8)
            {
                ssassert(false, "Unexpected TrimBy format");
            }
            stb.backwards = (backwards != 0);
            srf.trim.Add(&stb);
        } else if(strcmp(line, "AddSurface")==0) {
            sh->surface.Add(&srf);
            srf = {};
        } else if(StrStartsWith(line, "Curve ")) {
            int isExact;
            if(sscanf(line, "Curve %x %d %d %x %x",
                &(crv.h.v),
                &(isExact),
                &(crv.exact.deg),
                &(crv.surfA.v), &(crv.surfB.v)) != 5)
            {
                ssassert(false, "Unexpected Curve format");
            }
            crv.isExact = (isExact != 0);
        } else if(StrStartsWith(line, "CCtrl ")) {
            int i;
            Vector c;
            double w;
            if(sscanf(line, "CCtrl %d %lf %lf %lf Weight %lf",
                                &i, &(c.x), &(c.y), &(c.z), &w) != 5)
            {
                ssassert(false, "Unexpected CCtrl format");
            }
            crv.exact.ctrl[i] = c;
            crv.exact.weight[i] = w;
        } else if(StrStartsWith(line, "CurvePt ")) {
            SCurvePt scpt;
            int vertex;
            if(sscanf(line, "CurvePt %d %lf %lf %lf",
                &vertex,
                &(scpt.p.x), &(scpt.p.y), &(scpt.p.z)) != 4)
            {
                ssassert(false, "Unexpected CurvePt format");
            }
            scpt.vertex = (vertex != 0);
            crv.pts.Add(&scpt);
        } else if(strcmp(line, "AddCurve")==0) {
            sh->curve.Add(&crv);
            crv = {};
        } else if(LooksLikeNewerData(line)) {
            // What a newer version writes, which a linked sketch can do without.
        } else ssassert(false, "Unexpected operation");
    }

    fclose(fh);
    return true;
}

static Platform::MessageDialog::Response LocateImportedFile(const Platform::Path &filename,
                                                            bool canCancel) {
    Platform::MessageDialogRef dialog = CreateMessageDialog(SS.GW.window);

    using Platform::MessageDialog;
    if(!dialog) {
        // When running the headless CLI version no dialog is possible, so
        // decline to locate the file.
        dbp("The linked file '%s' is not present; continuing without it.",
            filename.raw.c_str());
        return MessageDialog::Response::NO;
    }

    dialog->SetType(MessageDialog::Type::QUESTION);
    dialog->SetTitle(C_("title", "Missing File"));
    dialog->SetMessage(ssprintf(C_("dialog", "The linked file “%s” is not present."),
                                filename.raw.c_str()));
    dialog->SetDescription(C_("dialog", "Do you want to locate it manually?\n\n"
                                        "If you decline, any geometry that depends on "
                                        "the missing file will be permanently removed."));
    dialog->AddButton(C_("button", "&Yes"), MessageDialog::Response::YES,
                      /*isDefault=*/true);
    dialog->AddButton(C_("button", "&No"), MessageDialog::Response::NO);
    if(canCancel) {
        dialog->AddButton(C_("button", "&Cancel"), MessageDialog::Response::CANCEL);
    }

    // FIXME(async): asyncify this call
    return dialog->RunModal();
}

// What was loaded of a linked file, kept while the file has what it had when
// it was loaded, as long as it's linked; so that undo, which loads every
// linked file again, needn't parse a large one each time, and the entities
// made from what was loaded can be kept, it being the same load. What it has
// is read to tell, not when it was written: a file can be written twice in
// the time a file system counts as one.
struct LinkedFileLoad {
    size_t              size;
    size_t              hash;
    // Which load of a linked file this is, counting all of them.
    uint32_t            loaded;
    EntityList          entity;
    SMesh               mesh;
    SShell              shell;
    // All the styles the file has, to import those that we don't have yet.
    std::vector<Style>  styles;
    bool                linked;

    void Clear() {
        entity.Clear();
        mesh.Clear();
        shell.Clear();
        styles.clear();
    }
};
static std::map<Platform::Path, LinkedFileLoad, Platform::PathLess> linkedLoads;
static uint32_t linkedLoadCount = 0;

// Into a group, what a linked file has, from when it was loaded before if it
// hasn't been written since, or else loaded now; false if it can't be.
static bool LoadLinkedFile(Group *g) {
    std::string data;
    if(!ReadFile(g->linkFile, &data)) {
        auto it = linkedLoads.find(g->linkFile);
        if(it != linkedLoads.end()) {
            it->second.Clear();
            linkedLoads.erase(it);
        }
        return false;
    }
    size_t size = data.size(), hash = std::hash<std::string>()(data);
    data.clear();
    data.shrink_to_fit();
    auto it = linkedLoads.find(g->linkFile);
    if(it != linkedLoads.end() && it->second.size == size && it->second.hash == hash) {
        LinkedFileLoad &load = it->second;
        load.entity.DeepCopyInto(&g->impEntity);
        g->impMesh.MakeFromCopyOf(&load.mesh);
        g->impShell.MakeFromCopyOf(&load.shell);
        for(Style &s : load.styles) {
            if(SK.style.FindByIdNoOops(s.h) == nullptr) SK.style.Add(&s);
        }
        g->impLoaded = load.loaded;
        load.linked = true;
        return true;
    }
    if(it != linkedLoads.end()) {
        it->second.Clear();
        linkedLoads.erase(it);
    }

    std::vector<Style> styles;
    if(!SS.LoadEntitiesFromFile(g->linkFile, &g->impEntity, &g->impMesh, &g->impShell,
                                &styles)) {
        return false;
    }
    LinkedFileLoad &load = linkedLoads[g->linkFile];
    load.size = size;
    load.hash = hash;
    load.loaded = g->impLoaded;
    g->impEntity.DeepCopyInto(&load.entity);
    load.mesh.MakeFromCopyOf(&g->impMesh);
    load.shell.MakeFromCopyOf(&g->impShell);
    load.styles = std::move(styles);
    load.linked = true;
    return true;
}

void SolveSpaceUI::ForgetLinkedLoads() {
    for(auto &it : linkedLoads) it.second.Clear();
    linkedLoads.clear();
}

bool SolveSpaceUI::ReloadAllLinked(const Platform::Path &saveFile, bool canCancel) {
    Platform::SettingsRef settings = Platform::GetSettings();

    std::map<Platform::Path, Platform::Path, Platform::PathLess> linkMap;

    allConsistent = false;

    for(auto &it : linkedLoads) it.second.linked = false;

    for(Group &g : SK.group) {
        if(g.type != Group::Type::LINKED) continue;

        g.impEntity.Clear();
        g.impMesh.Clear();
        g.impShell.Clear();
        // So that the entities made from what was loaded before aren't kept,
        // unless what's loaded now is that again.
        g.impLoaded = ++linkedLoadCount;

        // If we prompted for this specific file before, don't ask again.
        if(linkMap.count(g.linkFile)) {
            g.linkFile = linkMap[g.linkFile];
        }

try_again:
        if(LoadLinkedFile(&g)) {
            // Its entities' handles are the group's, numbered on, so no more
            // than there's room for before the next group's; a file that's
            // grown since, past that, is left out.
            size_t room = (size_t)g.EntityBlocksRoom() * 0x10000 - 1;
            if(g.remap.size() + g.impEntity.n > room) {
                size_t mapped = g.remap.size();
                for(Entity &e : g.impEntity) mapped += (g.remap.find({ e.h, 0 }) == g.remap.end());
                if(mapped > room) {
                    Error(_("The linked file '%s' has %d entities, more than its group has "
                            "room for, %d, before the group after it; it's left out."),
                          g.linkFile.raw.c_str(), g.impEntity.n, (int)room);
                    g.impEntity.Clear();
                    g.impMesh.Clear();
                    g.impShell.Clear();
                    continue;
                }
            }
            // We loaded the data, good. Now import its dependencies as well.
            for(Entity &e : g.impEntity) {
                if(e.type != Entity::Type::IMAGE) continue;
                if(!ReloadLinkedImage(g.linkFile, &e.file, canCancel)) {
                    return false;
                }
            }
            if(g.IsTriangleMeshAssembly())
                g.forceToMesh = true;
        } else if(linkMap.count(g.linkFile) == 0) {
            dbp("Missing file for group: %s", g.name.c_str());
            // The file was moved; prompt the user for its new location.
            const auto linkFileRelative = g.linkFile.RelativeTo(saveFile);
            switch(LocateImportedFile(linkFileRelative, canCancel)) {
                case Platform::MessageDialog::Response::YES: {
                    Platform::FileDialogRef dialog = Platform::CreateOpenFileDialog(SS.GW.window);
                    dialog->AddFilters(Platform::SolveSpaceLinkFileFilters);
                    dialog->ThawChoices(settings, "LinkSketch");
                    dialog->SuggestFilename(linkFileRelative);
                    if(dialog->RunModal()) {
                        dialog->FreezeChoices(settings, "LinkSketch");
                        linkMap[g.linkFile] = dialog->GetFilename();
                        g.linkFile = dialog->GetFilename();
                        goto try_again;
                    } else {
                        if(canCancel) return false;
                        break;
                    }
                }

                case Platform::MessageDialog::Response::NO:
                    linkMap[g.linkFile].Clear();
                    // Geometry will be pruned by GenerateAll().
                    break;

                case Platform::MessageDialog::Response::CANCEL:
                    return false;

                default:
                    ssassert(false, "Unexpected dialog response");
            }
        } else {
            // User was already asked to and refused to locate a missing linked file.
        }
    }

    for(Request &r : SK.request) {
        if(r.type != Request::Type::IMAGE) continue;

        if(!ReloadLinkedImage(saveFile, &r.file, canCancel)) {
            return false;
        }
    }

    // And what was loaded of files no longer linked is let go.
    for(auto it = linkedLoads.begin(); it != linkedLoads.end();) {
        if(it->second.linked) {
            ++it;
        } else {
            it->second.Clear();
            it = linkedLoads.erase(it);
        }
    }

    return true;
}

bool SolveSpaceUI::ReloadLinkedImage(const Platform::Path &saveFile,
                                     Platform::Path *filename, bool canCancel) {
    Platform::SettingsRef settings = Platform::GetSettings();

    std::shared_ptr<Pixmap> pixmap;
    bool promptOpenFile = false;
    if(filename->IsEmpty()) {
        // We're prompting the user for a new image.
        promptOpenFile = true;
    } else {
        auto image = SS.images.find(*filename);
        if(image != SS.images.end()) return true;

        pixmap = Pixmap::ReadPng(*filename);
        if(pixmap == NULL) {
            // The file was moved; prompt the user for its new location.
            switch(LocateImportedFile(filename->RelativeTo(saveFile), canCancel)) {
                case Platform::MessageDialog::Response::YES:
                    promptOpenFile = true;
                    break;

                case Platform::MessageDialog::Response::NO:
                    // We don't know where the file is, record it as absent.
                    break;

                case Platform::MessageDialog::Response::CANCEL:
                    return false;

                default:
                    ssassert(false, "Unexpected dialog response");
            }
        }
    }

    if(promptOpenFile) {
        Platform::FileDialogRef dialog = Platform::CreateOpenFileDialog(SS.GW.window);
        dialog->AddFilters(Platform::RasterFileFilters);
        dialog->ThawChoices(settings, "LinkImage");
        dialog->SuggestFilename(filename->RelativeTo(saveFile));
        if(dialog->RunModal()) {
            dialog->FreezeChoices(settings, "LinkImage");
            *filename = dialog->GetFilename();
            pixmap = Pixmap::ReadPng(*filename);
            if(pixmap == NULL) {
                Error("The image '%s' is corrupted.", filename->raw.c_str());
            }
            // We know where the file is now, good.
        } else if(canCancel) {
            return false;
        }
    }

    // We loaded the data, good.
    SS.images[*filename] = pixmap;
    return true;
}

} // namespace SolveSpace
