#pragma once

#include <ros2/cgal/MeshGenerationFromImage.h>


#define SQR(X)   ((X)*(X))

#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
using namespace CGAL::parameters;
#endif

namespace ros2::cgal
{


MeshGenerationFromImage::MeshGenerationFromImage()
    :  d_image("image","image input",this)
    , d_transform(initData(&d_transform, "transform" , "12-param vector for trans, rot, scale, ..."))
    , d_features( initData (&d_features, "features", "features (1D) that will be preserved in the mesh"))
    , d_newX0( initData (&d_newX0, "outputPoints", "New Rest position coordinates from the tetrahedral generation"))
    , d_tetrahedra(initData(&d_tetrahedra, "outputTetras", "List of tetrahedra"))
    , d_tetraDomain(initData(&d_tetraDomain, "outputTetrasDomains", "domain of each tetrahedron"))
    , d_outputCellData(initData(&d_outputCellData, "outputCellData", "Output cell data"))
    , d_frozen(initData(&d_frozen, false, "frozen", "true to prohibit recomputations of the mesh"))
    , d_edgeSize(initData(&d_edgeSize, 2.0, "edgeSize", "Edge size criterium (needed for polyline features"))
    , d_facetAngle(initData(&d_facetAngle, 25.0, "facetAngle", "Lower bound for the angle in degrees of the surface mesh facets"))
    , d_facetSize(initData(&d_facetSize, 0.15, "facetSize", "Uniform upper bound for the radius of the surface Delaunay balls"))
    , d_facetApproximation(initData(&d_facetApproximation, 0.008, "facetApproximation", "Upper bound for the center-center distances of the surface mesh facets"))
    , d_cellRatio(initData(&d_cellRatio, 4.0, "cellRatio", "Upper bound for the radius-edge ratio of the tetrahedra"))
    , d_cellSize(initData(&d_cellSize, 1.0, "cellSize", "Uniform upper bound for the circumradii of the tetrahedra in the mesh"))
    , d_label(initData(&d_label, "label", "label to be resized to a specific cellSize"))
    , d_labelCellSize(initData(&d_labelCellSize, "labelCellSize", "Uniform upper bound for the circumradii of the tetrahedra in the mesh by label"))
    , d_labelCellData(initData(&d_labelCellData, "labelCellData", "1D cell data by label"))
    , d_odt(initData(&d_odt, false, "odt", "activate odt optimization"))
    , d_lloyd(initData(&d_lloyd, false, "lloyd", "activate lloyd optimization"))
    , d_perturb(initData(&d_perturb, false, "perturb", "activate perturb optimization"))
    , d_exude(initData(&d_exude, false, "exude", "activate exude optimization"))
    , d_odtMaxIt(initData(&d_odtMaxIt, 200, "odt_max_it", "odt max iteration number"))
    , d_lloydMaxIt(initData(&d_lloydMaxIt, 200, "lloyd_max_it", "lloyd max iteration number"))
    , d_perturbMaxTime(initData(&d_perturbMaxTime, 20.0, "perturb_max_time", "perturb maxtime"))
    , d_exudeMaxTime(initData(&d_exudeMaxTime, 20.0, "exude_max_time", "exude max time"))
    , d_ordering(initData(&d_ordering, 0, "ordering", "Output points and elements ordering (0 = none, 1 = longest bbox axis)"))
//    , d_drawTetras(initData(&d_drawTetras, false, "drawTetras", "display generated tetra mesh"))
{
    c_imageCallback.addInput(&d_image);
    c_imageCallback.addCallback(std::bind(&MeshGenerationFromImage::doUpdate,this));

}

template<class T1, class T2> bool compare_pair_first(const std::pair<T1,T2>& e1, const std::pair<T1,T2>& e2)
{
    return e1.first < e2.first;
}


void MeshGenerationFromImage::init()
{
    d_newX0.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);
    d_tetrahedra.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);
    d_tetraDomain.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);
    d_outputCellData.setOption(flow::DataOption::OUT|flow::DataOption::NO_SAVE);

    d_edgeSize.setOption(flow::DataOption::IN);
    d_features.setOption(flow::DataOption::IN);
    d_frozen.setOption(flow::DataOption::IN);
    d_facetAngle.setOption(flow::DataOption::IN);
    d_facetSize.setOption(flow::DataOption::IN);
    d_facetApproximation.setOption(flow::DataOption::IN);
    d_cellRatio.setOption(flow::DataOption::IN);
    d_cellSize.setOption(flow::DataOption::IN);
    d_label.setOption(flow::DataOption::IN);
    d_labelCellSize.setOption(flow::DataOption::IN);
    d_labelCellData.setOption(flow::DataOption::IN);
    d_odt.setOption(flow::DataOption::IN);
    d_lloyd.setOption(flow::DataOption::IN);
    d_perturb.setOption(flow::DataOption::IN);
    d_exude.setOption(flow::DataOption::IN);
    d_odtMaxIt.setOption(flow::DataOption::IN);
    d_lloydMaxIt.setOption(flow::DataOption::IN);
    d_perturbMaxTime.setOption(flow::DataOption::IN);
    d_exudeMaxTime.setOption(flow::DataOption::IN);
    d_ordering.setOption(flow::DataOption::IN);
    d_image.setOption(flow::DataOption::IN|flow::DataOption::NO_SAVE);
    d_transform.setOption(flow::DataOption::IN|flow::DataOption::NO_SAVE);
//    d_drawTetras.setOption(flow::DataOption::IN);
}



template <class C3t3>
int countWellCentered(C3t3& c3t3)
{
    int nb_in = 0;
    const typename C3t3::Triangulation& tri = c3t3.triangulation();
    for (typename C3t3::Cell_iterator cit = c3t3.cells_begin(); cit != c3t3.cells_end(); ++cit )
    {
        if (K().has_on_bounded_side_3_object()(tri.tetrahedron(cit),tri.dual(cit)))
        {
            ++nb_in;
        }
    }
    return nb_in;
}

template <class C3t3,class Obj>
void printStats(C3t3& c3t3, Obj* obj, const char* step = "")
{
    int nb_in = countWellCentered(c3t3);

    std::cout << step << ":  number of tetra     = " << c3t3.number_of_cells() << std::endl;
    std::cout << step << ":  well-centered tetra = " << ((double)nb_in/(double)c3t3.number_of_cells())*100 << "%"<< std::endl;
}


void MeshGenerationFromImage::doUpdate()
{
    auto newPoints = d_newX0.beginEdit();
    auto tetrahedra = d_tetrahedra.beginEdit();
    auto tetraDomain = d_tetraDomain.beginEdit();

    auto fts = d_features.beginEdit();


    if (d_frozen.getValue())
        return;

    newPoints->clear();
    tetrahedra->clear();
    tetraDomain->clear();

    // Create domain
    std::cout << "Create domain"<<std::endl;;
    CGAL::Image_3 image3;


    if(!(d_image.getBaseValue()->empty()))
    {
        const unsigned char * rawImg = d_image.getBaseValue()->data();
        image::ImageTransform inT = d_transform.getValue();

        unsigned dataSize = d_image.getBaseValue()->depth()*d_image.getBaseValue()->height()*d_image.getBaseValue()->width()*d_image.getBaseValue()->channels();
        unsigned char  *volumearray =new  unsigned char[dataSize];
        unsigned char  *vptr= volumearray;
        memcpy(vptr, rawImg, dataSize*sizeof(unsigned char));

        _image* vrnimage = _initImage();
        vrnimage->vectMode = VM_SCALAR;
        //image dimension
        vrnimage->xdim = d_image.getBaseValue()->width(); //columns
        vrnimage->ydim = d_image.getBaseValue()->height(); //rows
        vrnimage->zdim = d_image.getBaseValue()->depth(); //planes
        vrnimage->vdim = 1; //vectorial dimension
        //voxel size
        vrnimage->vx = d_transform.getValue().getScale()[0];
        vrnimage->vy = d_transform.getValue().getScale()[1];
        vrnimage->vz = d_transform.getValue().getScale()[2];
        //image translation
        vrnimage->tx = float(d_transform.getValue().getPos()[0]);
        vrnimage->ty = float(d_transform.getValue().getPos()[1]);
        vrnimage->tz = float(d_transform.getValue().getPos()[2]);
        //image rotation
        vrnimage->rx = float(d_transform.getValue().getOrientation()[0]);
        vrnimage->ry = float(d_transform.getValue().getOrientation()[1]);
        vrnimage->rz = float(d_transform.getValue().getOrientation()[2]);
        vrnimage->endianness = END_LITTLE;
        vrnimage->wdim = 1;
        vrnimage->wordKind = WK_FIXED;
        vrnimage->sign = SGN_UNSIGNED;
        vrnimage->data = ImageIO_alloc(dataSize);
        memcpy(vrnimage->data,(void*)volumearray,dataSize);
        image3 = CGAL::Image_3(vrnimage);
    }
    else
    {
        std::cerr << "ERROR : image filename is empty"<<std::endl;
        return;
    }


    Mesh_domain domain(image3);

    int volume_dimension = 3;
    Sizing_field size(d_cellSize.getValue());

    if (d_label.getValue().size() == d_labelCellSize.getValue().size())
	{
        for (unsigned int i=0; i<d_label.getValue().size(); ++i)
		{
            size.set_size(d_labelCellSize.getValue()[i], volume_dimension,
                domain.index_from_subdomain_index(d_label.getValue()[i]));
		}
	}
	else
	{
        std::cerr << "ERROR : label and labelCellSize must have the same size... otherwise cellSize "
            << d_cellSize.getValue() << " will be apply for all layers"<<std::endl;;
	}


#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
    std::cout << "Create Mesh"<<std::endl;;
    Mesh_criteria criteria(edge_size=d_edgeSize.getValue(),
        facet_angle=d_facetAngle.getValue(), facet_size=d_facetSize.getValue(), facet_distance=d_facetApproximation.getValue(),
        cell_radius_edge=d_cellRatio.getValue(), cell_size=size);

    size_t nfts = fts->size();
    Polylines polylines (nfts);

    if (nfts > 0)
        std::cout << "Explicitly defined 0D features: #" << nfts<<std::endl;;

    size_t fi = 0;

    Vector3 translation = Vector3(image3.image()->tx, image3.image()->ty, image3.image()->tz);
    for (Polylines::iterator l = polylines.begin(); l != polylines.end(); l++, fi++) {
        Vec3d ft = (*fts)[fi];

        ft = ft - translation;

        K::Point_3 p=K::Point_3(ft[0],ft[1], ft[2]);
        l->push_back(p);
        K::Point_3 p1=K::Point_3(ft[0], ft[1], ft[2]);
        l->push_back(p1);
    }
    domain.add_features(polylines.begin(), polylines.end());

    C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());


#else
    // Set mesh criteria
    Facet_criteria facet_criteria(d_facetAngle.getValue(), d_facetSize.getValue(), d_facetApproximation.getValue()); // angle, size, approximation
    Cell_criteria cell_criteria(d_cellRatio.getValue(), d_cellSize.getValue()); // radius-edge ratio, size
    Mesh_criteria criteria(facet_criteria, cell_criteria);

    msg_info(this) << "Create Mesh";
    C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(domain, criteria, no_perturb(), no_exude());
#endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
    printStats(c3t3,this,"Initial mesh");
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)
    std::cout << "Optimize Mesh"<<std::endl;;
    if(d_lloyd.getValue())
    {
        CGAL::lloyd_optimize_mesh_3(c3t3, domain, max_iteration_number=d_lloydMaxIt.getValue());
        printStats(c3t3,this,"Lloyd");
    }
    if(d_odt.getValue())
    {
        CGAL::odt_optimize_mesh_3(c3t3, domain, max_iteration_number=d_odtMaxIt.getValue());
        printStats(c3t3,this,"ODT");
    }
#if CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
    if(d_perturb.getValue())
    {
        CGAL::perturb_mesh_3(c3t3, domain, time_limit=d_perturbMaxTime.getValue());
        printStats(c3t3,this,"Perturb");
    }
    if(d_exude.getValue())
    {
        CGAL::exude_mesh_3(c3t3, time_limit=d_exudeMaxTime.getValue());
        printStats(c3t3,this,"Exude");
    }
#else
    if(d_perturb.getValue())
    {
        CGAL::perturb_mesh_3(c3t3, domain, max_time=d_perturbMaxTime.getValue());
        printStats(c3t3,this,"Perturb");
    }
    if(d_exude.getValue())
    {
        CGAL::exude_mesh_3(c3t3, max_time=d_exudeMaxTime.getValue());
        printStats(c3t3,this,"Exude");
    }
#endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,6,0)
#endif // CGAL_VERSION_NR >= CGAL_VERSION_NUMBER(3,5,0)


    const Tr& tr = c3t3.triangulation();
    std::map<Vertex_handle, int> Vnbe;

    for( Cell_iterator cit = c3t3.cells_begin() ; cit != c3t3.cells_end() ; ++cit )
    {
        for (int i=0; i<4; i++)
            ++Vnbe[cit->vertex(i)];
    }
    std::map<Vertex_handle, int> V;
    newPoints->clear();
    int inum = 0;
    int notconnected = 0;
    Point bbmin, bbmax;
    for( Finite_vertices_iterator vit = tr.finite_vertices_begin(); vit != tr.finite_vertices_end(); ++vit)
    {
        Point_3 pointCgal = vit->point();
        Point p;
        p[0] = CGAL::to_double(pointCgal.x());
        p[1] = CGAL::to_double(pointCgal.y());
        p[2] = CGAL::to_double(pointCgal.z());
        if (Vnbe.find(vit) == Vnbe.end() || Vnbe[vit] <= 0)
        {
            std::cout << "Un-connected point: " << p<<std::endl;;;
            ++notconnected;
        }
        else
        {
            V[vit] = inum++;
            if (newPoints->empty())
                bbmin = bbmax = p;
            else
                for (unsigned int c=0; c<p.size(); c++)
                    if (p[c] < bbmin[c]) bbmin[c] = p[c]; else if (p[c] > bbmax[c]) bbmax[c] = p[c];

            Vector3 rotation = Vector3(image3.image()->rx, image3.image()->ry, image3.image()->rz);
            Quat q = Quat::createQuaterFromEuler(rotation*M_PI/180.0);
            p= q.rotate(p);

            Vector3 translation = Vector3(image3.image()->tx, image3.image()->ty, image3.image()->tz);
            newPoints->push_back(p+translation);
        }
    }
    if (notconnected > 0)
        std::cout << notconnected << " points are not connected to the mesh."<<std::endl;   ;

    tetrahedra->clear();
    tetraDomain->clear();
    m_tetraDomainLabels.clear();
    for( Cell_iterator cit = c3t3.cells_begin() ; cit != c3t3.cells_end() ; ++cit )
    {
        Tetra tetra;

        for (int i=0; i<4; i++)
            tetra[i] = V[cit->vertex(i)];
        tetrahedra->push_back(tetra);
        if( std::find(m_tetraDomainLabels.begin(),m_tetraDomainLabels.end(),c3t3.subdomain_index(cit)) == m_tetraDomainLabels.end()) {
            m_tetraDomainLabels.push_back(c3t3.subdomain_index(cit));
        }
        tetraDomain->push_back(c3t3.subdomain_index(cit));
    }

    size_t nbp = newPoints->size();
    size_t nbe = tetrahedra->size();

    switch(d_ordering.getValue())
    {
    case 0: break;
    case 1:
    {
        int axis = 0;
        for (int c=1; c<3; c++)
            if (bbmax[c]-bbmin[c] > bbmax[axis]-bbmin[axis]) axis=c;
        std::cout << "Ordering along the " << (char)('X'+axis) << " axis."<<std::endl;;
        std::vector< std::pair<float,int> > sortArray;
        for (size_t i=0; i<nbp; ++i)
            sortArray.push_back(std::make_pair((float)(*newPoints)[i][axis], i));
        std::sort(sortArray.begin(), sortArray.end(), compare_pair_first<float,int>);
        std::vector<int> old2newP;
        old2newP.resize(nbp);
        std::vector<Vec3d> oldPoints = (*newPoints);
        for (size_t i=0; i<nbp; ++i)
        {
            (*newPoints)[i] = oldPoints[sortArray[i].second];
            old2newP[sortArray[i].second] = i;
        }
        for (size_t e=0; e<nbe; ++e)
        {
            for (int i=0; i<4; i++)
                (*tetrahedra)[e][i] = old2newP[(*tetrahedra)[e][i]];
        }
        std::vector< std::pair<int,int> > sortArray2;
        for (size_t e=0; e<nbe; ++e)
        {
            unsigned int p = (*tetrahedra)[e][0];
            for (int i=0; i<4; i++)
                if ((*tetrahedra)[e][i] < p) p = (*tetrahedra)[e][i];
            sortArray2.push_back(std::make_pair(p,e));
        }
        std::sort(sortArray2.begin(), sortArray2.end(), compare_pair_first<int,int>);
        SeqTetrahedra oldTetrahedra = (*tetrahedra);
        std::vector<int> oldTetraDomains = (*tetraDomain);
        for (size_t i=0; i<nbe; ++i)
        {
            (*tetrahedra)[i] = oldTetrahedra[sortArray2[i].second];
            (*tetraDomain)[i] = oldTetraDomains[sortArray2[i].second];
        }
        break;
    }
    default: break;
    }

    auto data = d_outputCellData.beginEdit();
    data->clear();
    if (d_label.getValue().size() != d_labelCellData.getValue().size())
    {
        auto labeldata = d_labelCellData.beginEdit();
        labeldata->resize(d_label.getValue().size());
        std::cerr << "ERROR : label and labelCellData must have the same size... otherwise 0.0 will be apply for all layers"<<std::endl;;
    }
    if(d_labelCellData.getValue().size() > tetraDomain->size() + 1 )
    for (unsigned int i = 0 ; i < tetraDomain->size(); i++)
    {
        data->push_back(d_labelCellData.getValue()[(*tetraDomain)[i]-1]);
    }

    std::cerr << "Generated mesh: " << nbp << " points, " << nbe << " tetrahedra."<<std::endl;;

    d_frozen.setValue(true);

    d_newX0.endEdit();
    d_tetrahedra.endEdit();
    d_tetraDomain.endEdit();
    d_features.endEdit();
}

//
//void MeshGenerationFromImage::draw(const sofa::core::visual::VisualParams* vparams)
//{
//    if (d_drawTetras.getValue())
//    {
//        helper::ReadAccessor< Data<VecCoord> > x = d_newX0;
//        helper::ReadAccessor< Data<SeqTetrahedra> > tetrahedra = d_tetrahedra;
//        helper::ReadAccessor< Data< vector<int> > > tetraDomain = d_tetraDomain;
//
//        vparams->drawTool()->setLightingEnabled(false);
//        std::vector< std::vector<type::Vector3> > pointsDomains[4];
//        for(unsigned int i=0; i<4; ++i)
//            pointsDomains[i].resize(m_tetraDomainLabels.size());
//        int domainLabel = 0;
//        for(unsigned int i=0; i<tetrahedra.size(); ++i)
//        {
//            domainLabel =  std::find(m_tetraDomainLabels.begin(), m_tetraDomainLabels.end(),tetraDomain[i]) - m_tetraDomainLabels.begin();
//
//            int a = tetrahedra[i][0];
//            int b = tetrahedra[i][1];
//            int c = tetrahedra[i][2];
//            int d = tetrahedra[i][3];
//            Coord center = (x[a]+x[b]+x[c]+x[d])*0.125;
//            Coord pa = (x[a]+center)*Real(0.666667);
//            Coord pb = (x[b]+center)*Real(0.666667);
//            Coord pc = (x[c]+center)*Real(0.666667);
//            Coord pd = (x[d]+center)*Real(0.666667);
//
//            pointsDomains[0][domainLabel].push_back(pa);
//            pointsDomains[0][domainLabel].push_back(pb);
//            pointsDomains[0][domainLabel].push_back(pc);
//
//            pointsDomains[1][domainLabel].push_back(pb);
//            pointsDomains[1][domainLabel].push_back(pc);
//            pointsDomains[1][domainLabel].push_back(pd);
//
//            pointsDomains[2][domainLabel].push_back(pc);
//            pointsDomains[2][domainLabel].push_back(pd);
//            pointsDomains[2][domainLabel].push_back(pa);
//
//            pointsDomains[3][domainLabel].push_back(pd);
//            pointsDomains[3][domainLabel].push_back(pa);
//            pointsDomains[3][domainLabel].push_back(pb);
//        }
//
//        for(size_t i=0; i<m_tetraDomainLabels.size(); i++)
//        {
//            vparams->drawTool()->drawTriangles(pointsDomains[0][i], sofa::type::RGBAColor(fmod(i*0.5,1.5), fmod(0.5-fmod(i*0.5,1.5),1.5)-0.1, 1.0-fmod(i*0.5,1.5), 1));
//            vparams->drawTool()->drawTriangles(pointsDomains[1][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.1, fmod(0.5-fmod(i*0.5,1.5),1.5)-0.2, 1.0-fmod(i*0.5,1.5), 1));
//            vparams->drawTool()->drawTriangles(pointsDomains[2][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.2, fmod(0.5-fmod(i*0.5,1.5),1.5)-0.3, 1.0-fmod(i*0.5,1.5), 1));
//            vparams->drawTool()->drawTriangles(pointsDomains[3][i], sofa::type::RGBAColor(fmod(i*0.5,1.5)-0.3, fmod(0.5-fmod(i*0.5,1.5),1.5), 1.0-fmod(i*0.5,1.5), 1));
//        }
//    }
//}

} //cgal

