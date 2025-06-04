/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#pragma once

#include <assist/cgal/task/DecimateMesh.h>
#include <assist/core/type/vector.h>
#include <iostream>
#include <fstream>

#include <assist/core/model/TaskPolicy.h>


namespace assist::cgal
{

DecimateMesh::DecimateMesh()
    : d_inVertices(initLink(&d_inVertices, "inputVertices", "List of vertices"))
    , d_inTriangles(initLink(&d_inTriangles, "inputTriangles", "List of triangles"))
    , d_edgesTarget(initParams(&d_edgesTarget, "targetedNumberOfEdges", "Desired number of edges after simplification"))
    , d_edgesRatio(initParams(&d_edgesRatio, "targetedRatioOfEdges", "Ratio between the number of edges and number of initial edges"))
    , d_outVertices(initLink(&d_outVertices, "outputPoints", "New vertices after decimation") )
    , d_outTriangles(initLink(&d_outTriangles, "outputTriangles", "New triangles after decimation") )
    , d_outNormals(initLink(&d_outNormals, "outputNormals", "New normals after decimation") )
{

    m_localTask = installTask("execute", std::bind(&DecimateMesh::execute,this,std::placeholders::_1))
    .addRequirements(core::TaskRequirement_Connected::create({&d_inVertices,&d_inTriangles,&d_outVertices,&d_outTriangles,&d_outNormals}))
    .addInputs(core::TaskInput_OnTaskValidation::create())
    ;

    auto callback = [this]() {
        if (m_localTask->isRequirementMet())
            m_localTask->execute(NULL);
    };

    d_edgesTarget.addCallback(this,callback);
    d_edgesRatio.addCallback(this,callback);


}


void DecimateMesh::execute(core::TaskEvent *)
{
    // Writes topology into CGAL containers
    Surface surface;
    geometry_to_surface(surface);

    // Edge collapse simplification method

    std::cout << "Initial mesh has " << d_inVertices.getValue().size() << " vertices and " << d_inTriangles.getValue().size() << " triangles." << std::endl
               << "Processing mesh simplification..."<< std::endl;

    if (d_edgesTarget.getValue() != 0)
    {
        SMS::Count_stop_predicate<Surface> stop(d_edgesTarget.getValue());
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)
        SMS::edge_collapse(surface
                           ,stop
                   #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,-1)
                           ,CGAL::parameters::vertex_index_map( get(CGAL::vertex_external_index,surface))
                   #else
                           , CGAL::vertex_index_map(get(CGAL::vertex_external_index, surface))
                   #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,0)
                           .halfedge_index_map( get(CGAL::halfedge_external_index,surface  )));
#else
        SMS::edge_collapse(surface, stop, CGAL::vertex_index_map( boost::get(CGAL::vertex_external_index,surface)).edge_index_map( boost::get(CGAL::edge_external_index,surface  )));
#endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)

    }
    else if (d_edgesRatio.getValue() != 0)
    {
        SMS::Count_ratio_stop_predicate<Surface> stop(d_edgesRatio.getValue());
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)
        SMS::edge_collapse(surface
                           ,stop
                   #if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,-1)
                           ,CGAL::parameters::vertex_index_map( get(CGAL::vertex_external_index,surface))
                   #else
                           , CGAL::vertex_index_map(get(CGAL::vertex_external_index, surface))
                   #endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,7,0)
                           .halfedge_index_map( get(CGAL::halfedge_external_index,surface  )));
#else
        SMS::edge_collapse(surface, stop, CGAL::vertex_index_map( boost::get(CGAL::vertex_external_index,surface)).edge_index_map( boost::get(CGAL::edge_external_index,surface  )));
#endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(4,5,0)

    }
    else
    {
        std::cout << "You must add a stop condition using either targetedNumberOfEdges or targetedRatioOfEdges"<< std::endl ;
    }


    // Writes results from CGAL to SOFA
    surface_to_geometry(surface);

    // Computes normals
    computeNormals();


    std::cout << "DecimateMesh: Decimated mesh has " << d_outVertices.getValue().size() << " vertices and " << d_outTriangles.getValue().size() << " triangles." << std::endl;
    d_outVertices.endEdit();
    d_outTriangles.endEdit();
    d_outNormals.endEdit();
}

void DecimateMesh::computeNormals()
{
    auto & outVertices = d_outVertices.getValue();
    auto & outTriangles = d_outTriangles.getValue();

    auto & outNormals = d_outNormals.beginEdit();


    for (unsigned int i=0; i<outVertices.size(); i++)
    {
        outNormals.push_back(Vec3(0, 0, 0));
    }

    for (unsigned int t=0; t<outTriangles.size(); t++)
    {
        Vec3 a = outVertices[ outTriangles[t][0] ];
        Vec3 b = outVertices[ outTriangles[t][1] ];
        Vec3 c = outVertices[ outTriangles[t][2] ];

        Vec3 z = cross(b-a, c-a);
        z.normalize();

        outNormals[outTriangles[t][0]] += z;
        outNormals[outTriangles[t][1]] += z;
        outNormals[outTriangles[t][2]] += z;
    }

    for (unsigned int i=0; i<outNormals.size(); i++)
    {
        outNormals[i].normalize();
    }
}

void DecimateMesh::geometry_to_surface(Surface &s)
{


    const VecCoord &  inVertices = d_inVertices.getValue();
    const SeqTriangles & inTriangles = d_inTriangles.getValue();

    typedef Surface::HalfedgeDS HalfedgeDS;
    typedef geometry_to_surface_op< HalfedgeDS> GTSO;

    GTSO gen(inVertices, inTriangles);
    s.delegate(gen);
}

void DecimateMesh::surface_to_geometry(Surface &s)
{
    auto & outVertices = d_outVertices.beginEdit();
    auto & outTriangles = d_outTriangles.beginEdit();

    for ( Surface::Facet_iterator fit( s.facets_begin() ), fend( s.facets_end() ); fit != fend; ++fit )
    {
        if ( fit->is_triangle() )
        {
            int indices[3];
            int tick = 0;

            Surface::Halfedge_around_facet_circulator hit( fit->facet_begin() ), hend( hit );
            do
            {
                Point p = hit->vertex()->point();

                if ( tick < 3 )
                {
                    bool toBeAdded = testVertexAndFindIndex(Vec3(p.x(), p.y(), p.z()), indices[tick++]);
                    if (!toBeAdded)
                    {
                        outVertices.push_back(Coord(p.x(), p.y(), p.z()));
                    }
                }
                else
                {
                    std::cerr << "We've got facets with more than 3 vertices even though the facet reported to be trianglular..." <<std::endl;
                }

            }
            while( ++hit != hend );

            outTriangles.push_back( Triangle(indices[0], indices[1], indices[2]) );
        }
        else
        {
            std::cerr << "Skipping non-trianglular facet" << std::endl;
        }

    }
}

// --------------------------------------------------------------------------------------
// Tests if a vertex is already in the list and returns its index if it was
// Returns true if the vertex is in the list and false if it needs to be added
// --------------------------------------------------------------------------------------
bool DecimateMesh::testVertexAndFindIndex(const Vec3 &vertex, int &index)
{
    const VecCoord & outVertices = d_outVertices.getValue();
    Vec3 outVertex;

    bool alreadyHere = false;

    for (unsigned int v=0; v< outVertices.size(); v++)
    {
        outVertex = Vec3(outVertices[v][0], outVertices[v][1], outVertices[v][2]);
        if ( (outVertex-vertex).norm() < 0.0000001)
        {
            alreadyHere = true;
            index = v;
        }
    }
    if (alreadyHere == false)
    {
        index = (int)outVertices.size();
    }

    return alreadyHere;
}


} //cgal
